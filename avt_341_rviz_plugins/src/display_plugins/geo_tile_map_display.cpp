#include <avt_341_rviz_plugins/display_plugins/geo_tile_map_display.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include <QColor>
#include <QCryptographicHash>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QFont>
#include <QFontMetricsF>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QPainter>
#include <QSaveFile>
#include <QStandardPaths>

#include <OgreQuaternion.h>
#include <OgreSceneNode.h>

#include <geometry_msgs/msg/pose.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>

#include <rviz_common/display_context.hpp>
#include <rviz_common/frame_manager_iface.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>
#include <rviz_common/properties/status_property.hpp>
#include <rviz_common/properties/string_property.hpp>
#include <rviz_common/properties/tf_frame_property.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/view_manager.hpp>

namespace avt_341::rviz_plugins
{

using rviz_common::properties::BoolProperty;
using rviz_common::properties::EnumProperty;
using rviz_common::properties::FloatProperty;
using rviz_common::properties::IntProperty;
using rviz_common::properties::StatusProperty;
using rviz_common::properties::StringProperty;
using rviz_common::properties::TfFrameProperty;

namespace
{
constexpr int kMaxTileRadius = 8;
constexpr int kMaxAttempts = 3;
constexpr int kRetryDelaySeconds = 10;
constexpr int kTransferTimeoutMs = 20000;
constexpr int kMaxCacheAgeDays = 30;
constexpr double kRelayoutDistance = 20000.0;
constexpr int kFollowFix = 0;
constexpr int kLatch = 1;
const char* const kUserAgent = "avt_341_rviz_plugins GeoTileMap (RViz display)";
} // namespace

GeoTileMapDisplay::GeoTileMapDisplay()
{
    tile_url_ = new StringProperty(
        "Tile URL", "https://tile.openstreetmap.org/{z}/{x}/{y}.png",
        "URL template of an XYZ (slippy map) raster tile source. {z}, {x} and {y} are "
        "replaced by the zoom level and tile indices; {-y} gives the flipped (TMS) row "
        "and {s} a subdomain (a, b, c). A file:// URL or a folder path reads tiles from "
        "disk. Check the provider's terms of use: most need an API key in the URL, which "
        "is then saved in the RViz config.",
        this, SLOT( updateTileSource() ), this );

    zoom_ = new IntProperty(
        "Zoom", 17,
        "Tile zoom level. Each level halves the ground size of a pixel: 17 is about 1 m "
        "per pixel at mid latitudes, and 19 is the deepest level most servers provide.",
        this, SLOT( updateCoverage() ), this );
    zoom_->setMin( 8 );
    zoom_->setMax( 22 );

    radius_ = new FloatProperty(
        "Radius", 300.0f,
        "Distance (m) around the latest fix to cover with tiles, up to 8 tiles each way. "
        "Lower the zoom to cover a larger area.",
        this, SLOT( updateCoverage() ), this );
    radius_->setMin( 0.0f );

    reference_frame_ = new TfFrameProperty(
        "Reference Frame", "map",
        "World-fixed TF frame the imagery is laid flat in (its X-Y plane, at Z = 0).",
        this, nullptr, false );

    frame_yaw_ = new FloatProperty(
        "Frame Yaw", 0.0f,
        "Counter-clockwise angle (rad) from east to the reference frame's +X axis. 0 for "
        "an east-north-up frame (X east, Y north).",
        this );

    antenna_frame_ = new TfFrameProperty(
        "Antenna Frame", "",
        "TF frame the fixes are measured at. Leave empty to use the frame_id of the "
        "NavSatFix message.",
        this, nullptr, false );

    anchor_mode_ = new EnumProperty(
        "Anchor", "Follow Fix",
        "How the imagery is tied to the reference frame. Follow Fix re-aligns it to every "
        "fix, so it moves with GPS noise. Latch aligns it once, to the first valid fix "
        "after it is selected or the display is enabled or reset, and then keeps it rigid "
        "in the reference frame.",
        this, SLOT( updateAnchorMode() ), this );
    anchor_mode_->addOption( "Follow Fix", kFollowFix );
    anchor_mode_->addOption( "Latch", kLatch );

    alpha_ = new FloatProperty(
        "Alpha", 1.0f, "Opacity of the imagery (1 = opaque).",
        this, SLOT( updateAppearance() ), this );
    alpha_->setMin( 0.0f );
    alpha_->setMax( 1.0f );

    draw_under_ = new BoolProperty(
        "Draw Behind", true,
        "Draw the imagery beneath everything else so other displays render on top.",
        this, SLOT( updateAppearance() ), this );

    attribution_ = new StringProperty(
        "Attribution", QString::fromUtf8( "\xC2\xA9 OpenStreetMap contributors" ),
        "Credit shown in the lower-right corner of the view, as tile providers require. "
        "Leave empty to hide it.",
        this, SLOT( updateAttribution() ), this );

    cache_directory_ = new StringProperty(
        "Cache Directory", "",
        "Downloaded tiles are kept here and reused for 30 days, or for as long as the "
        "server cannot be reached. Delete the folder to force a refresh.",
        this );
    cache_directory_->setReadOnly( true );

    network_ = new QNetworkAccessManager( this );
    connect( network_, &QNetworkAccessManager::finished, this, &GeoTileMapDisplay::onTileReply );
}

GeoTileMapDisplay::~GeoTileMapDisplay()
{
    clearTiles();
}

void GeoTileMapDisplay::onInitialize()
{
    RTDClass::onInitialize();
    reference_frame_->setFrameManager( context_->getFrameManager() );
    antenna_frame_->setFrameManager( context_->getFrameManager() );

    rviz_common::RenderPanel* panel = context_->getViewManager()->getRenderPanel();
    if ( panel != nullptr && panel->getRenderWindow() != nullptr )
    {
        attribution_overlay_ =
            std::make_unique<ScreenOverlay>( scene_manager_, panel->getRenderWindow() );
        attribution_overlay_->setPlacement( ScreenCorner::BottomRight, QPointF( 8.0, 8.0 ) );
        attribution_overlay_->setVisible( isEnabled() );
    }

    updateTileSource();
}

void GeoTileMapDisplay::onEnable()
{
    RTDClass::onEnable();
    if ( attribution_overlay_ )
    {
        attribution_overlay_->setVisible( true );
    }
}

void GeoTileMapDisplay::onDisable()
{
    RTDClass::onDisable();
    if ( attribution_overlay_ )
    {
        attribution_overlay_->setVisible( false );
    }
}

void GeoTileMapDisplay::fixedFrameChanged()
{
    context_->queueRender();
}

void GeoTileMapDisplay::reset()
{
    RTDClass::reset();
    clearTiles();
    anchor_ = Anchor{};
    anchor_latched_ = false;
    has_fix_ = false;
    layout_valid_ = false;
    has_center_ = false;
    if ( !source_valid_ )
    {
        setStatus( StatusProperty::Error, "Tile URL", "The URL needs {z}, {x} and {y} placeholders" );
    }
}

void GeoTileMapDisplay::update( float /*wall_dt*/, float /*ros_dt*/ )
{
    retryTiles();
    renderAttribution();
    updateTransform();
}

void GeoTileMapDisplay::processMessage( sensor_msgs::msg::NavSatFix::ConstSharedPtr msg )
{
    if ( !std::isfinite( msg->latitude ) || !std::isfinite( msg->longitude ) ||
         std::abs( msg->latitude ) > kMaxTileLatitude || std::abs( msg->longitude ) > 180.0 )
    {
        setStatus( StatusProperty::Error, "Fix", "Latitude / longitude out of range" );
        return;
    }
    if ( msg->status.status == sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX )
    {
        setStatus( StatusProperty::Warn, "Fix", "Receiver reports no fix" );
        return;
    }

    const LatLon fix{ msg->latitude, msg->longitude };
    setStatus( StatusProperty::Ok, "Fix",
               QString( "%1, %2" ).arg( fix.lat, 0, 'f', 6 ).arg( fix.lon, 0, 'f', 6 ) );

    if ( anchor_mode_->getOptionInt() == kFollowFix || !anchor_latched_ )
    {
        Ogre::Vector3 antenna;
        if ( !antennaPosition( *msg, antenna ) )
        {
            return;
        }
        anchor_.valid = true;
        anchor_.fix = fix;
        anchor_.x = antenna.x;
        anchor_.y = antenna.y;
        anchor_latched_ = true;
    }

    has_fix_ = true;
    last_fix_ = fix;
    updateTiles();
    context_->queueRender();
}

bool GeoTileMapDisplay::antennaPosition( const sensor_msgs::msg::NavSatFix& msg, Ogre::Vector3& position )
{
    std::string frame = antenna_frame_->getFrameStd();
    if ( frame.empty() )
    {
        frame = msg.header.frame_id;
    }
    if ( frame.empty() )
    {
        setStatus( StatusProperty::Error, "Antenna Frame",
                   "The NavSatFix has no frame_id; set Antenna Frame" );
        return false;
    }

    auto* fm = context_->getFrameManager();
    const rclcpp::Time stamp( msg.header.stamp, RCL_ROS_TIME );
    const auto lookup = [&]( const std::string& name, Ogre::Vector3& p, Ogre::Quaternion& q ) {
        return fm->getTransform( name, stamp, p, q ) || fm->getTransform( name, p, q );
    };

    const std::string reference = reference_frame_->getFrameStd();
    Ogre::Vector3 reference_position;
    Ogre::Quaternion reference_orientation;
    if ( !lookup( reference, reference_position, reference_orientation ) )
    {
        setMissingTransformToFixedFrame( reference );
        return false;
    }

    Ogre::Vector3 antenna_position;
    Ogre::Quaternion antenna_orientation;
    if ( !lookup( frame, antenna_position, antenna_orientation ) )
    {
        setStatus( StatusProperty::Error, "Antenna Frame",
                   QString( "No transform from [%1] to the fixed frame" )
                       .arg( QString::fromStdString( frame ) ) );
        return false;
    }

    position = reference_orientation.Inverse() * ( antenna_position - reference_position );
    setStatus( StatusProperty::Ok, "Antenna Frame", QString::fromStdString( frame ) );
    return true;
}

void GeoTileMapDisplay::updateTileSource()
{
    url_template_ = tile_url_->getString().trimmed();
    source_valid_ = url_template_.contains( "{z}" ) && url_template_.contains( "{x}" ) &&
                    ( url_template_.contains( "{y}" ) || url_template_.contains( "{-y}" ) );

    cache_root_.clear();
    if ( !source_valid_ )
    {
        setStatus( StatusProperty::Error, "Tile URL", "The URL needs {z}, {x} and {y} placeholders" );
        cache_directory_->setString( "" );
    }
    else
    {
        deleteStatus( "Tile URL" );
        const QUrl sample = tileUrl( TileKey{} );
        if ( sample.isLocalFile() )
        {
            cache_directory_->setString( "Not used for local tiles" );
        }
        else
        {
            const QByteArray hash =
                QCryptographicHash::hash( url_template_.toUtf8(), QCryptographicHash::Sha1 )
                    .toHex()
                    .left( 10 );
            cache_root_ = QStandardPaths::writableLocation( QStandardPaths::GenericCacheLocation ) +
                          "/avt_341_rviz_plugins/geo_tiles/" + sample.host() + "_" +
                          QString::fromLatin1( hash );
            cache_directory_->setString( QDir::toNativeSeparators( cache_root_ ) );
        }
    }

    clearTiles();
    has_center_ = false;
    updateTiles();
    updateTileStatus();
    if ( initialized() )
    {
        context_->queueRender();
    }
}

void GeoTileMapDisplay::updateCoverage()
{
    has_center_ = false;
    updateTiles();
    if ( initialized() )
    {
        context_->queueRender();
    }
}

void GeoTileMapDisplay::updateAnchorMode()
{
    anchor_latched_ = false;
}

void GeoTileMapDisplay::updateAppearance()
{
    for ( auto& entry : tiles_ )
    {
        if ( entry.second.image )
        {
            entry.second.image->setAlpha( alpha_->getFloat() );
            entry.second.image->setDrawUnder( draw_under_->getBool() );
        }
    }
    if ( initialized() )
    {
        context_->queueRender();
    }
}

void GeoTileMapDisplay::updateAttribution()
{
    attribution_dirty_ = true;
    if ( initialized() )
    {
        context_->queueRender();
    }
}

void GeoTileMapDisplay::updateTiles()
{
    if ( !initialized() || !has_fix_ || !source_valid_ )
    {
        return;
    }

    if ( layout_valid_ )
    {
        const EastNorth offset = ToEastNorth( layout_origin_, last_fix_ );
        if ( std::hypot( offset.east, offset.north ) > kRelayoutDistance )
        {
            layout_valid_ = false;
        }
    }
    if ( !layout_valid_ )
    {
        clearTiles();
        has_center_ = false;
        layout_origin_ = last_fix_;
        layout_valid_ = true;
    }

    const int zoom = zoom_->getInt();
    const int tiles_per_side = 1 << zoom;
    const TileXY position = LatLonToTile( last_fix_, zoom );
    TileKey center;
    center.z = zoom;
    center.x = std::clamp( static_cast<int>( std::floor( position.x ) ), 0, tiles_per_side - 1 );
    center.y = std::clamp( static_cast<int>( std::floor( position.y ) ), 0, tiles_per_side - 1 );

    const double tile_size = TileSizeMeters( last_fix_.lat, zoom );
    const int wanted_radius = static_cast<int>( std::ceil( radius_->getFloat() / tile_size ) );
    const int radius = std::min( wanted_radius, kMaxTileRadius );

    if ( has_center_ && center == center_ && radius == tile_radius_ )
    {
        return;
    }
    center_ = center;
    tile_radius_ = radius;
    has_center_ = true;

    const QString coverage = QString( "%1 x %1 tiles of %2 m" ).arg( 2 * radius + 1 ).arg( tile_size, 0, 'f', 0 );
    if ( wanted_radius > kMaxTileRadius )
    {
        setStatus( StatusProperty::Warn, "Coverage",
                   coverage + QString( "; radius limited to %1 m at this zoom" )
                                  .arg( kMaxTileRadius * tile_size, 0, 'f', 0 ) );
    }
    else
    {
        setStatus( StatusProperty::Ok, "Coverage", coverage );
    }

    for ( auto it = tiles_.begin(); it != tiles_.end(); )
    {
        const TileKey& key = it->first;
        if ( key.z != zoom || std::abs( key.x - center.x ) > radius || std::abs( key.y - center.y ) > radius )
        {
            releaseTile( it->second );
            it = tiles_.erase( it );
        }
        else
        {
            ++it;
        }
    }

    std::vector<TileKey> missing;
    for ( int dx = -radius; dx <= radius; ++dx )
    {
        for ( int dy = -radius; dy <= radius; ++dy )
        {
            const TileKey key{ zoom, center.x + dx, center.y + dy };
            if ( key.x < 0 || key.x >= tiles_per_side || key.y < 0 || key.y >= tiles_per_side )
            {
                continue;
            }
            if ( tiles_.find( key ) == tiles_.end() )
            {
                missing.push_back( key );
            }
        }
    }
    const auto distance = [&center]( const TileKey& key ) {
        const int dx = key.x - center.x;
        const int dy = key.y - center.y;
        return dx * dx + dy * dy;
    };
    std::sort( missing.begin(), missing.end(), [&distance]( const TileKey& a, const TileKey& b ) {
        return distance( a ) < distance( b );
    } );
    for ( const TileKey& key : missing )
    {
        tiles_.emplace( key, Tile{} );
        requestTile( key );
    }

    updateTileStatus();
}

void GeoTileMapDisplay::requestTile( const TileKey& key )
{
    Tile& tile = tiles_[key];
    tile.retry_pending = false;
    tile.reading_cache = false;

    QUrl url = tileUrl( key );
    if ( !cache_root_.isEmpty() )
    {
        const QFileInfo cached( cachePath( key ) );
        if ( cached.exists() &&
             cached.lastModified().daysTo( QDateTime::currentDateTime() ) < kMaxCacheAgeDays )
        {
            url = QUrl::fromLocalFile( cached.absoluteFilePath() );
            tile.reading_cache = true;
        }
    }

    QNetworkRequest request( url );
    request.setHeader( QNetworkRequest::UserAgentHeader, kUserAgent );
    request.setAttribute( QNetworkRequest::RedirectPolicyAttribute,
                          QNetworkRequest::NoLessSafeRedirectPolicy );
    request.setTransferTimeout( kTransferTimeoutMs );
    tile.reply = network_->get( request );
    pending_.insert( tile.reply, key );
}

void GeoTileMapDisplay::onTileReply( QNetworkReply* reply )
{
    reply->deleteLater();
    const auto pending = pending_.find( reply );
    if ( pending == pending_.end() )
    {
        return;
    }
    const TileKey key = pending.value();
    pending_.erase( pending );

    const auto found = tiles_.find( key );
    if ( found == tiles_.end() )
    {
        return;
    }
    Tile& tile = found->second;
    tile.reply = nullptr;
    const bool from_cache = tile.reading_cache;
    tile.reading_cache = false;

    QByteArray data;
    QImage image;
    if ( reply->error() == QNetworkReply::NoError )
    {
        data = reply->readAll();
        image = QImage::fromData( data );
    }

    if ( !image.isNull() )
    {
        if ( !from_cache && !cache_root_.isEmpty() )
        {
            storeTile( key, data );
        }
        showTile( key, tile, image );
    }
    else if ( from_cache )
    {
        QFile::remove( cachePath( key ) );
        requestTile( key );
        return;
    }
    else
    {
        const QImage stale = cache_root_.isEmpty() ? QImage() : QImage( cachePath( key ) );
        if ( !stale.isNull() )
        {
            showTile( key, tile, stale );
        }
        else
        {
            const QNetworkReply::NetworkError error = reply->error();
            last_error_ = error == QNetworkReply::NoError ? QString( "Tile is not a readable image" )
                                                          : reply->errorString();
            ++tile.attempts;
            const bool rejected = error >= QNetworkReply::ContentAccessDenied &&
                                  error <= QNetworkReply::UnknownContentError;
            if ( !rejected && tile.attempts < kMaxAttempts )
            {
                tile.retry_pending = true;
                tile.retry_at = std::chrono::steady_clock::now() +
                                std::chrono::seconds( kRetryDelaySeconds * tile.attempts );
            }
            else
            {
                tile.unavailable = true;
            }
        }
    }

    updateTileStatus();
    context_->queueRender();
}

void GeoTileMapDisplay::showTile( const TileKey& key, Tile& tile, const QImage& image )
{
    const LatLon north_west = TileToLatLon( key.x, key.y, key.z );
    const LatLon south_east = TileToLatLon( key.x + 1, key.y + 1, key.z );
    const auto corner = [this]( double lat, double lon ) {
        const EastNorth p = ToEastNorth( layout_origin_, LatLon{ lat, lon } );
        return Ogre::Vector3( static_cast<float>( p.east ), static_cast<float>( p.north ), 0.0f );
    };

    tile.image = std::make_unique<MapImage>( scene_manager_, scene_node_ );
    tile.image->setMipmaps( true );
    tile.image->setAlpha( alpha_->getFloat() );
    tile.image->setDrawUnder( draw_under_->getBool() );
    tile.image->setImage( image, { corner( south_east.lat, north_west.lon ),
                                   corner( south_east.lat, south_east.lon ),
                                   corner( north_west.lat, south_east.lon ),
                                   corner( north_west.lat, north_west.lon ) } );
    if ( !tiles_visible_ )
    {
        tile.image->node()->setVisible( false );
    }
    tile.retry_pending = false;
    tile.unavailable = false;
}

void GeoTileMapDisplay::storeTile( const TileKey& key, const QByteArray& data ) const
{
    const QString path = cachePath( key );
    QDir().mkpath( QFileInfo( path ).absolutePath() );
    QSaveFile file( path );
    if ( file.open( QIODevice::WriteOnly ) )
    {
        file.write( data );
        file.commit();
    }
}

void GeoTileMapDisplay::releaseTile( Tile& tile )
{
    if ( tile.reply != nullptr )
    {
        QNetworkReply* reply = tile.reply;
        tile.reply = nullptr;
        pending_.remove( reply );
        reply->abort();
        reply->deleteLater();
    }
}

void GeoTileMapDisplay::clearTiles()
{
    const QList<QNetworkReply*> replies = pending_.keys();
    pending_.clear();
    for ( QNetworkReply* reply : replies )
    {
        reply->abort();
        reply->deleteLater();
    }
    tiles_.clear();
    last_error_.clear();
}

void GeoTileMapDisplay::retryTiles()
{
    const auto now = std::chrono::steady_clock::now();
    for ( auto& entry : tiles_ )
    {
        if ( entry.second.retry_pending && now >= entry.second.retry_at )
        {
            requestTile( entry.first );
        }
    }
}

void GeoTileMapDisplay::updateTileStatus()
{
    if ( tiles_.empty() )
    {
        deleteStatus( "Tiles" );
        return;
    }

    int loaded = 0;
    int failed = 0;
    for ( const auto& entry : tiles_ )
    {
        loaded += entry.second.image ? 1 : 0;
        failed += ( entry.second.unavailable || entry.second.retry_pending ) ? 1 : 0;
    }

    const QString summary = QString( "%1 of %2 loaded" ).arg( loaded ).arg( tiles_.size() );
    if ( failed > 0 )
    {
        setStatus( StatusProperty::Warn, "Tiles",
                   summary + QString( ", %1 failed: %2" ).arg( failed ).arg( last_error_ ) );
    }
    else
    {
        setStatus( StatusProperty::Ok, "Tiles", summary );
    }
}

void GeoTileMapDisplay::updateTransform()
{
    if ( !anchor_.valid || !layout_valid_ )
    {
        setTilesVisible( false );
        return;
    }

    // Tiles are laid out east-north around layout_origin_; place that layout so the
    // anchor fix lands on the antenna position.
    const double yaw = -static_cast<double>( frame_yaw_->getFloat() );
    const double c = std::cos( yaw );
    const double s = std::sin( yaw );
    const EastNorth anchor = ToEastNorth( layout_origin_, anchor_.fix );

    geometry_msgs::msg::Pose pose;
    pose.position.x = anchor_.x - ( c * anchor.east - s * anchor.north );
    pose.position.y = anchor_.y - ( s * anchor.east + c * anchor.north );
    pose.position.z = 0.0;
    pose.orientation.z = std::sin( 0.5 * yaw );
    pose.orientation.w = std::cos( 0.5 * yaw );

    const std::string frame = reference_frame_->getFrameStd();
    Ogre::Vector3 position;
    Ogre::Quaternion orientation;
    auto* fm = context_->getFrameManager();
    if ( fm->transform( frame, context_->getClock()->now(), pose, position, orientation ) ||
         fm->transform(
             frame, rclcpp::Time( 0, 0, context_->getClock()->get_clock_type() ),
             pose, position, orientation ) )
    {
        scene_node_->setPosition( position );
        scene_node_->setOrientation( orientation );
        setTilesVisible( true );
        setTransformOk();
    }
    else
    {
        setTilesVisible( false );
        setMissingTransformToFixedFrame( frame );
    }
}

void GeoTileMapDisplay::setTilesVisible( bool visible )
{
    if ( visible == tiles_visible_ )
    {
        return;
    }
    tiles_visible_ = visible;
    scene_node_->setVisible( visible );
}

void GeoTileMapDisplay::renderAttribution()
{
    if ( !attribution_overlay_ )
    {
        return;
    }
    const double ratio = attribution_overlay_->pixelRatio();
    if ( !attribution_dirty_ && ratio == attribution_ratio_ )
    {
        return;
    }
    attribution_dirty_ = false;
    attribution_ratio_ = ratio;

    const QString text = attribution_->getString().trimmed();
    if ( text.isEmpty() )
    {
        attribution_overlay_->setImage( QImage() );
        return;
    }

    QFont font;
    font.setPixelSize( 11 );
    const QFontMetricsF metrics( font );
    const QSizeF size( std::ceil( metrics.horizontalAdvance( text ) ) + 10.0, std::ceil( metrics.height() ) + 4.0 );

    QImage image( ( size * ratio ).toSize(), QImage::Format_ARGB32_Premultiplied );
    image.setDevicePixelRatio( ratio );
    image.fill( QColor( 255, 255, 255, 200 ) );
    QPainter painter( &image );
    painter.setRenderHint( QPainter::TextAntialiasing );
    painter.setFont( font );
    painter.setPen( QColor( 40, 40, 40 ) );
    painter.drawText( QRectF( QPointF( 0.0, 0.0 ), size ), Qt::AlignCenter, text );
    painter.end();
    attribution_overlay_->setImage( image );
}

QUrl GeoTileMapDisplay::tileUrl( const TileKey& key ) const
{
    QString url = url_template_;
    url.replace( "{z}", QString::number( key.z ) );
    url.replace( "{x}", QString::number( key.x ) );
    url.replace( "{-y}", QString::number( ( 1 << key.z ) - 1 - key.y ) );
    url.replace( "{y}", QString::number( key.y ) );
    url.replace( "{s}", QString( QChar( 'a' + ( key.x + key.y ) % 3 ) ) );
    return QUrl::fromUserInput( url );
}

QString GeoTileMapDisplay::cachePath( const TileKey& key ) const
{
    return QString( "%1/%2/%3/%4.tile" ).arg( cache_root_ ).arg( key.z ).arg( key.x ).arg( key.y );
}

} // namespace avt_341::rviz_plugins

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS( avt_341::rviz_plugins::GeoTileMapDisplay, rviz_common::Display )
