#ifndef GEO_TILE_MAP_DISPLAY_H
#define GEO_TILE_MAP_DISPLAY_H

#ifndef Q_MOC_RUN
#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <tuple>

#include <QByteArray>
#include <QHash>
#include <QImage>
#include <QString>
#include <QUrl>

#include <OgreVector3.h>

#include <rviz_common/ros_topic_display.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include <avt_341_rviz_plugins/primitives/geo_tile_math.h>
#include <avt_341_rviz_plugins/primitives/map_image.h>
#include <avt_341_rviz_plugins/primitives/screen_overlay.h>
#endif

class QNetworkAccessManager;
class QNetworkReply;

namespace rviz_common {
namespace properties {
class BoolProperty;
class EnumProperty;
class FloatProperty;
class IntProperty;
class StringProperty;
class TfFrameProperty;
} // namespace properties
} // namespace rviz_common

namespace avt_341 {
namespace rviz_plugins {

/// RViz display that lays GIS raster map tiles (XYZ / slippy map) flat on the ground
/// around the position reported on a sensor_msgs/NavSatFix topic.
///
/// A fix ties a geodetic position to the antenna's TF position in the reference frame;
/// tiles are placed from that anchor, the Frame Yaw property and each tile's corner
/// coordinates. Tiles come from a URL template (remote server or local folder) and
/// downloads are cached on disk.
class GeoTileMapDisplay : public rviz_common::RosTopicDisplay<sensor_msgs::msg::NavSatFix>
{
    Q_OBJECT

public:
    GeoTileMapDisplay();
    ~GeoTileMapDisplay() override;

    void onInitialize() override;
    void update( float wall_dt, float ros_dt ) override;
    void reset() override;

protected:
    void onEnable() override;
    void onDisable() override;
    void fixedFrameChanged() override;
    void processMessage( sensor_msgs::msg::NavSatFix::ConstSharedPtr msg ) override;

private Q_SLOTS:
    void updateTileSource();
    void updateCoverage();
    void updateAnchorMode();
    void updateAppearance();
    void updateAttribution();
    void onTileReply( QNetworkReply* reply );

private:
    struct TileKey
    {
        int z = 0;
        int x = 0;
        int y = 0;

        bool operator<( const TileKey& other ) const
        {
            return std::tie( z, x, y ) < std::tie( other.z, other.x, other.y );
        }
        bool operator==( const TileKey& other ) const
        {
            return std::tie( z, x, y ) == std::tie( other.z, other.x, other.y );
        }
    };

    struct Tile
    {
        std::unique_ptr<MapImage> image;
        QNetworkReply* reply = nullptr;
        bool reading_cache = false;
        bool retry_pending = false;
        bool unavailable = false;
        int attempts = 0;
        std::chrono::steady_clock::time_point retry_at;
    };

    /// A fix and the position of its antenna in the reference frame.
    struct Anchor
    {
        bool valid = false;
        LatLon fix;
        double x = 0.0;
        double y = 0.0;
    };

    bool antennaPosition( const sensor_msgs::msg::NavSatFix& msg, Ogre::Vector3& position );
    void updateTiles();
    void requestTile( const TileKey& key );
    void showTile( const TileKey& key, Tile& tile, const QImage& image );
    void storeTile( const TileKey& key, const QByteArray& data ) const;
    void releaseTile( Tile& tile );
    void clearTiles();
    void retryTiles();
    void updateTileStatus();
    void updateTransform();
    void renderAttribution();
    void setTilesVisible( bool visible );

    QUrl tileUrl( const TileKey& key ) const;
    QString cachePath( const TileKey& key ) const;

    std::map<TileKey, Tile> tiles_;
    QNetworkAccessManager* network_ = nullptr;
    QHash<QNetworkReply*, TileKey> pending_;

    QString url_template_;
    QString cache_root_;
    bool source_valid_ = false;
    QString last_error_;

    Anchor anchor_;
    bool anchor_latched_ = false;
    bool has_fix_ = false;
    LatLon last_fix_;
    bool layout_valid_ = false;
    LatLon layout_origin_;
    bool has_center_ = false;
    TileKey center_;
    int tile_radius_ = 0;
    bool tiles_visible_ = false;

    std::unique_ptr<ScreenOverlay> attribution_overlay_;
    bool attribution_dirty_ = true;
    double attribution_ratio_ = 0.0;

    rviz_common::properties::StringProperty*  tile_url_ = nullptr;
    rviz_common::properties::IntProperty*     zoom_ = nullptr;
    rviz_common::properties::FloatProperty*   radius_ = nullptr;
    rviz_common::properties::TfFrameProperty* reference_frame_ = nullptr;
    rviz_common::properties::FloatProperty*   frame_yaw_ = nullptr;
    rviz_common::properties::TfFrameProperty* antenna_frame_ = nullptr;
    rviz_common::properties::EnumProperty*    anchor_mode_ = nullptr;
    rviz_common::properties::FloatProperty*   alpha_ = nullptr;
    rviz_common::properties::BoolProperty*    draw_under_ = nullptr;
    rviz_common::properties::StringProperty*  attribution_ = nullptr;
    rviz_common::properties::StringProperty*  cache_directory_ = nullptr;
};

} // end namespace rviz_plugins
} // end namespace avt_341

#endif // GEO_TILE_MAP_DISPLAY_H
