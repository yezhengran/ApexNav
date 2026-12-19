#pragma once
#include <Eigen/Core>
#include <plan_env/tracer_footprint.h>
#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

namespace apexnav_planner {

// Physical plan prefilter only. Unknown cells remain subject to the existing
// centerline checks and the live executor's independent full-footprint guard.
struct BodyRoute {
  using Point = Eigen::Vector2d;
  using Cell = Eigen::Vector2i;
  Point origin;
  double res;
  std::function<bool(const Cell&)> risk;
  TracerFootprint body=tracerFootprint(false);
  // Strict profile only. Applies to the reference point, independently of
  // the physical rectangle, so the inflation radius is never added twice.
  std::function<bool(const Cell&)> center_free{};
  // Only a zero-linear-speed pivot may use this exception. Keep the
  // distance relative to current odometry even when testing future bends.
  std::function<bool(const Cell&)> pivot_unknown{};
  Point pivot_base=Point::Zero();
  static constexpr double half_length=TracerFootprint::half_length, axle=.13;

  Cell index(const Point& p) const {
    return ((p-origin)/res).array().floor().cast<int>();
  }

  bool centerAllowed(const Cell& c, bool turning) const {
    if (!center_free || center_free(c)) return true;
    if (!turning || !pivot_unknown) return false;
    const Point middle=origin+res*(c.cast<double>()+Point::Constant(.5));
    return (middle-pivot_base).squaredNorm()<=1.+1e-12 && pivot_unknown(c);
  }

  bool centerLine(const Point& a, const Point& b, bool turning=false) const {
    if (!center_free) return true;
    if (!a.allFinite() || !b.allFinite() || !(res>=.02 && res<=.1) || (b-a).norm()>20.) return false;
    Cell last=index(a);
    if (!centerAllowed(last,turning)) return false;
    const int n=std::max(1,int(std::ceil(2.*(b-a).norm()/res)));
    for (int i=1;i<=n;++i) {
      const Cell k=index(i==n ? b : Point(a+(b-a)*(double(i)/n)));
      if (k==last) continue;
      if (!centerAllowed(k,turning)) return false;
      if (k.x()!=last.x() && k.y()!=last.y() &&
          (!centerAllowed(Cell(k.x(),last.y()),turning) ||
           !centerAllowed(Cell(last.x(),k.y()),turning))) return false;
      last=k;
    }
    return true;
  }

  // Separating axes for an oriented rectangle and an axis-aligned map cell.
  bool clearBox(Point p, double yaw, double front, double rear, double side) const {
    if (!p.allFinite() || !std::isfinite(yaw) || !(res>=.02 && res<=.1)) return false;
    const Point u(std::cos(yaw),std::sin(yaw)), v(-u.y(),u.x());
    const double hx=(front+rear)/2., hy=(body.left+body.right)/2.+side;
    const Point center=p+u*((front-rear)/2.)+v*((body.left-body.right)/2.);
    const Point extent=hx*u.cwiseAbs()+hy*v.cwiseAbs();
    const Cell lo=((center-extent-origin)/res).array().floor().cast<int>();
    const Cell hi=((center+extent-origin)/res).array().floor().cast<int>();
    const double pad=.5*res*(std::abs(u.x())+std::abs(u.y()));
    for (int x=lo.x();x<=hi.x();++x) for (int y=lo.y();y<=hi.y();++y) {
      Point d=origin+res*Point(x+.5,y+.5)-center;
      if (std::abs(u.dot(d))<=hx+pad && std::abs(v.dot(d))<=hy+pad && risk({x,y}))
        return false;
    }
    return true;
  }

  static Point dir(double a) { return {std::cos(a),std::sin(a)}; }

  bool pivot(const Point& at, double yaw, double heading) const {
    if (!std::isfinite(yaw) || !std::isfinite(heading)) return false;
    const double delta=std::remainder(heading-yaw,2*M_PI);
    const int steps=std::max(1,int(std::ceil(std::abs(delta)/.06)));
    // Farthest padded corner is < 0.8 m from the drive axle. Enclose
    // intermediate poses between the yaw samples, including the rear swing.
    const double pad=body.allowance+.8*std::abs(delta)/steps/2.;
    const Point center=at+axle*dir(yaw);
    Point last=at;
    for (int i=0;i<=steps;++i) {
      const double a=yaw+delta*i/steps;
      const Point next=center-axle*dir(a);
      if (!centerLine(last,next,true) || !clearBox(next,a,half_length+pad,half_length+pad,pad)) return false;
      last=next;
    }
    return true;
  }

  bool leg(const Point& at, double yaw, const Point& end) const {
    const Point d=end-at;
    const double length=d.norm();
    if (!d.allFinite() || length>20. || length<1e-5 || !centerLine(at,end)) return false;
    const double a=std::atan2(d.y(),d.x());
    if (!pivot(at,yaw,a)) return false;
    // Include both the nominal polyline and the offset after rotating.
    const Point shifted=axle*(dir(yaw)-dir(a));
    const double extra=std::abs(shifted.dot(Point(-std::sin(a),std::cos(a))));
    return clearBox(at,a,length+half_length+body.allowance,
                    half_length+body.allowance-shifted.dot(dir(a)),body.allowance+extra);
  }

  bool path(Point at, double yaw, const std::vector<Point>& points, size_t first=1) const {
    if (points.size()<=first || !at.allFinite() || !std::isfinite(yaw)) return false;
    bool advanced=false;
    for (size_t i=first;i<points.size();++i) {
      const Point d=points[i]-at;
      const double length=d.norm();
      if (!d.allFinite() || length>20.) return false;
      if (length<1e-5) continue;
      const double a=std::atan2(d.y(),d.x());
      if (!leg(at,yaw,points[i])) return false;
      advanced=true;
      at=points[i];
      yaw=a;
    }
    return advanced;
  }
};
}  // namespace apexnav_planner
