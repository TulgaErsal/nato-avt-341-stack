#include <gtest/gtest.h>

#include <cmath>

#include <avt_341_rviz_plugins/primitives/geo_tile_math.h>

using namespace avt_341::rviz_plugins;

TEST( GeoTileMath, TileCoordinatesOfKnownPoints )
{
    const TileXY origin = LatLonToTile( LatLon{ 0.0, 0.0 }, 1 );
    EXPECT_NEAR( origin.x, 1.0, 1e-12 );
    EXPECT_NEAR( origin.y, 1.0, 1e-12 );

    const TileXY north_west = LatLonToTile( LatLon{ kMaxTileLatitude, -180.0 }, 5 );
    EXPECT_NEAR( north_west.x, 0.0, 1e-6 );
    EXPECT_NEAR( north_west.y, 0.0, 1e-6 );

    const TileXY south_east = LatLonToTile( LatLon{ -kMaxTileLatitude, 180.0 }, 5 );
    EXPECT_NEAR( south_east.x, 32.0, 1e-6 );
    EXPECT_NEAR( south_east.y, 32.0, 1e-6 );
}

TEST( GeoTileMath, TileRoundTrip )
{
    const LatLon point{ 47.1684, -88.4891 };
    for ( int zoom = 8; zoom <= 22; ++zoom )
    {
        const TileXY tile = LatLonToTile( point, zoom );
        const LatLon back = TileToLatLon( tile.x, tile.y, zoom );
        EXPECT_NEAR( back.lat, point.lat, 1e-9 );
        EXPECT_NEAR( back.lon, point.lon, 1e-9 );
    }
}

TEST( GeoTileMath, TileRowsGrowSouthAndColumnsEast )
{
    const LatLon north_west = TileToLatLon( 100, 200, 10 );
    const LatLon south_east = TileToLatLon( 101, 201, 10 );
    EXPECT_GT( south_east.lon, north_west.lon );
    EXPECT_LT( south_east.lat, north_west.lat );
}

TEST( GeoTileMath, TileSize )
{
    EXPECT_NEAR( TileSizeMeters( 0.0, 0 ), 40075016.686, 0.01 );
    EXPECT_NEAR( TileSizeMeters( 60.0, 10 ), 40075016.686 / 2.0 / 1024.0, 0.01 );
}

TEST( GeoTileMath, EastNorthOfSmallOffsets )
{
    // One millidegree at the equator: a * dLon east, a * (1 - e^2) * dLat north.
    const EastNorth east = ToEastNorth( LatLon{ 0.0, 0.0 }, LatLon{ 0.0, 0.001 } );
    EXPECT_NEAR( east.east, 111.3195, 1e-3 );
    EXPECT_NEAR( east.north, 0.0, 1e-3 );

    const EastNorth north = ToEastNorth( LatLon{ 0.0, 0.0 }, LatLon{ 0.001, 0.0 } );
    EXPECT_NEAR( north.east, 0.0, 1e-3 );
    EXPECT_NEAR( north.north, 110.5743, 1e-3 );

    const EastNorth mid = ToEastNorth( LatLon{ 45.0, 10.0 }, LatLon{ 45.0, 10.001 } );
    EXPECT_NEAR( mid.east, 78.847, 1e-2 );
    EXPECT_NEAR( mid.north, 0.0, 1e-3 );

    const EastNorth west = ToEastNorth( LatLon{ 45.0, 10.0 }, LatLon{ 45.0, 9.999 } );
    EXPECT_NEAR( west.east, -78.847, 1e-2 );
}

TEST( GeoTileMath, TileFootprintMatchesTileSize )
{
    const int zoom = 17;
    const LatLon point{ 47.1684, -88.4891 };
    const TileXY tile = LatLonToTile( point, zoom );
    const double x = std::floor( tile.x );
    const double y = std::floor( tile.y );

    const LatLon north_west = TileToLatLon( x, y, zoom );
    const LatLon south_east = TileToLatLon( x + 1.0, y + 1.0, zoom );
    const EastNorth extent = ToEastNorth( north_west, south_east );
    const double expected = TileSizeMeters( point.lat, zoom );

    EXPECT_NEAR( extent.east, expected, expected * 5e-3 );
    EXPECT_NEAR( -extent.north, expected, expected * 5e-3 );
}
