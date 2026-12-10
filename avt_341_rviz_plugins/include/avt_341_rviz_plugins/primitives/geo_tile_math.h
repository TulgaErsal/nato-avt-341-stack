#ifndef GEO_TILE_MATH_H
#define GEO_TILE_MATH_H

#include <algorithm>
#include <cmath>

namespace avt_341 {
namespace rviz_plugins {

/// WGS84 geodetic position, in degrees.
struct LatLon
{
    double lat = 0.0;
    double lon = 0.0;
};

/// Fractional XYZ (slippy map / Web Mercator) tile coordinates: x grows east, y grows south.
struct TileXY
{
    double x = 0.0;
    double y = 0.0;
};

/// Horizontal position in a local east-north tangent plane, in meters.
struct EastNorth
{
    double east = 0.0;
    double north = 0.0;
};

constexpr double kGeoPi = 3.14159265358979323846;
constexpr double kWgs84SemiMajorAxis = 6378137.0;
constexpr double kWgs84Flattening = 1.0 / 298.257223563;
constexpr double kWgs84EccentricitySq = kWgs84Flattening * ( 2.0 - kWgs84Flattening );
/// Latitude limit of the Web Mercator tile pyramid.
constexpr double kMaxTileLatitude = 85.05112878;

inline double DegToRad( double deg )
{
    return deg * kGeoPi / 180.0;
}

inline double RadToDeg( double rad )
{
    return rad * 180.0 / kGeoPi;
}

inline TileXY LatLonToTile( const LatLon& point, int zoom )
{
    const double n = std::ldexp( 1.0, zoom );
    const double lat = DegToRad( std::clamp( point.lat, -kMaxTileLatitude, kMaxTileLatitude ) );
    TileXY tile;
    tile.x = n * ( point.lon + 180.0 ) / 360.0;
    tile.y = n * ( 1.0 - std::asinh( std::tan( lat ) ) / kGeoPi ) / 2.0;
    return tile;
}

/// Geodetic position of a (fractional) tile coordinate; integer x, y give a tile's north-west corner.
inline LatLon TileToLatLon( double x, double y, int zoom )
{
    const double n = std::ldexp( 1.0, zoom );
    LatLon point;
    point.lon = x / n * 360.0 - 180.0;
    point.lat = RadToDeg( std::atan( std::sinh( kGeoPi * ( 1.0 - 2.0 * y / n ) ) ) );
    return point;
}

/// Ground length (m) of one tile edge at a latitude.
inline double TileSizeMeters( double lat_deg, int zoom )
{
    return 2.0 * kGeoPi * kWgs84SemiMajorAxis * std::cos( DegToRad( lat_deg ) ) / std::ldexp( 1.0, zoom );
}

/// Position of `point` in the east-north tangent plane at `origin` (both on the WGS84 ellipsoid).
inline EastNorth ToEastNorth( const LatLon& origin, const LatLon& point )
{
    struct Ecef
    {
        double x, y, z;
    };
    const auto to_ecef = []( const LatLon& p ) {
        const double lat = DegToRad( p.lat );
        const double lon = DegToRad( p.lon );
        const double n = kWgs84SemiMajorAxis /
                         std::sqrt( 1.0 - kWgs84EccentricitySq * std::sin( lat ) * std::sin( lat ) );
        return Ecef{ n * std::cos( lat ) * std::cos( lon ), n * std::cos( lat ) * std::sin( lon ),
                     n * ( 1.0 - kWgs84EccentricitySq ) * std::sin( lat ) };
    };

    const Ecef o = to_ecef( origin );
    const Ecef p = to_ecef( point );
    const double dx = p.x - o.x;
    const double dy = p.y - o.y;
    const double dz = p.z - o.z;

    const double lat0 = DegToRad( origin.lat );
    const double lon0 = DegToRad( origin.lon );
    EastNorth local;
    local.east = -std::sin( lon0 ) * dx + std::cos( lon0 ) * dy;
    local.north = -std::sin( lat0 ) * std::cos( lon0 ) * dx - std::sin( lat0 ) * std::sin( lon0 ) * dy +
                  std::cos( lat0 ) * dz;
    return local;
}

} // end namespace rviz_plugins
} // end namespace avt_341

#endif // GEO_TILE_MATH_H
