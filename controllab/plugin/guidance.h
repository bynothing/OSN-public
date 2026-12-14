#pragma once
#include <array>
#include <vector>
#include <cmath>
#include <algorithm>
#include <stdexcept>

namespace ocean {
using Point2=std::array<double,2>;
struct LosReference {size_t leg=0;double heading=0,cross_track=0,along_track=0,distance_to_end=0,integral=0;bool completed=false;};
// Line-of-sight path following: heading = path bearing - atan((cross-track + integral) / lookahead).
// The integral term (VEH-14) removes the steady cross-track offset a current causes: each update adds
// gain * cross-track * dt, clamped to +/- limit; it starts again from zero when the path switches to the next leg
// (the offset that holds one bearing is not the one that holds the next). gain = 0 is the plain law, unchanged.
// Same law as reference/oceansim_ref/actuation.py los_heading with the integral of autonomy.py RouteTrackPlanner.
class LineOfSight {
    std::vector<Point2> points;
    double lookahead,acceptance,integral_gain=0,integral_limit=0,integral=0;
    size_t leg=0;bool complete=false;
public:
    LineOfSight(std::vector<Point2> path,double ahead,double radius,double gain=0,double limit=0):points(std::move(path)),lookahead(ahead),acceptance(radius),integral_gain(gain),integral_limit(limit){
        if(points.size()<2||points.size()>256||!std::isfinite(ahead)||ahead<=0||!std::isfinite(radius)||radius<=0)
            throw std::invalid_argument("Invalid LOS path or lookahead");
        if(!std::isfinite(gain)||gain<0||!std::isfinite(limit)||limit<0||(gain>0)!=(limit>0))
            throw std::invalid_argument("The LOS integral needs a positive gain together with a positive limit (or neither)");
        for(size_t i=0;i<points.size();++i){for(double v:points[i])if(!std::isfinite(v))throw std::invalid_argument("Nonfinite waypoint");
            if(i&&std::hypot(points[i][0]-points[i-1][0],points[i][1]-points[i-1][1])<=2*radius)
                throw std::invalid_argument("Waypoint segments must exceed twice the acceptance radius");}
    }
    LosReference update(Point2 position,double dt=0){
        for(double v:position)if(!std::isfinite(v))throw std::invalid_argument("Nonfinite navigation position");
        if(!std::isfinite(dt)||dt<0)throw std::invalid_argument("Invalid guidance period");
        LosReference result;
        const size_t entered=leg;
        for(;;){const auto& a=points[leg];const auto& b=points[leg+1];const double dn=b[0]-a[0],de=b[1]-a[1],length=std::hypot(dn,de);
            const double north=position[0]-a[0],east=position[1]-a[1];
            result.leg=leg;result.cross_track=(-de*north+dn*east)/length;result.along_track=(dn*north+de*east)/length;
            result.distance_to_end=std::hypot(position[0]-b[0],position[1]-b[1]);
            const bool reached=result.distance_to_end<=acceptance || (result.along_track>=length && std::abs(result.cross_track)<=acceptance);
            if(reached&&leg+2<points.size()){++leg;continue;}
            if(reached&&leg+2==points.size())complete=true;
            double offset=result.cross_track;
            if(integral_gain>0){
                if(leg!=entered)integral=0;
                integral=std::clamp(integral+integral_gain*result.cross_track*dt,-integral_limit,integral_limit);
                offset+=integral;
            }
            result.integral=integral;
            result.heading=std::remainder(std::atan2(de,dn)-std::atan2(offset,lookahead),6.2831853071795864769);
            result.completed=complete;return result;
        }
    }
};
inline std::array<double,3> ned_to_body(const double* q,const std::array<double,3>& ned){
    const double w=q[0],x=q[1],y=q[2],z=q[3];
    return {(1-2*(y*y+z*z))*ned[0]+2*(x*y+w*z)*ned[1]+2*(x*z-w*y)*ned[2],
        2*(x*y-w*z)*ned[0]+(1-2*(x*x+z*z))*ned[1]+2*(y*z+w*x)*ned[2],
        2*(x*z+w*y)*ned[0]+2*(y*z-w*x)*ned[1]+(1-2*(x*x+y*y))*ned[2]};
}
inline double depth_pitch(double target,double measured,double speed,double gain,double limit){
    for(double v:{target,measured,speed,gain,limit})if(!std::isfinite(v))throw std::invalid_argument("Nonfinite depth guidance input");
    if(speed<=0||gain<=0||limit<=0||limit>=1.5707963267948966)throw std::invalid_argument("Depth guidance requires forward speed and a bounded pitch envelope");
    return std::clamp(-std::atan2(gain*(target-measured),speed),-limit,limit);
}
}
