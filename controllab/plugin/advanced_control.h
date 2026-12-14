#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace ocean {
enum class ControlKind:uint32_t {Lqr=2,Lqi=3,Smc=4,Ladrc=5,Mpc=6,CascadePid=7};
struct AdvancedParameters {
    ControlKind kind=ControlKind::Lqr;
    bool angular=false;
    uint32_t horizon=30,max_iterations=4000;
    double dt=.05,mass=100,damping=35,output_limit=100,integral_limit=100,rate_filter=.1,feedforward=0;
    std::array<double,3> weights{100,50,1};
    double input_weight=.1;
    double sliding_lambda=.8,sliding_gain=.5,boundary=.1;
    double control_bandwidth=.6,observer_bandwidth=3;
    double position_gain=.5,velocity_kp=100,velocity_ki=10,velocity_kd=0,rate_limit=1;
    double position_limit=100,delta_limit=100,tolerance=1e-5;
    void validate() const {
        for(double v:{dt,mass,damping,output_limit,integral_limit,rate_filter,feedforward,weights[0],weights[1],weights[2],input_weight,
            sliding_lambda,sliding_gain,boundary,control_bandwidth,observer_bandwidth,position_gain,velocity_kp,velocity_ki,velocity_kd,
            rate_limit,position_limit,delta_limit,tolerance})if(!std::isfinite(v))throw std::invalid_argument("Nonfinite controller parameter");
        if(static_cast<uint32_t>(kind)<2||static_cast<uint32_t>(kind)>7||dt<=0||dt>1||mass<=0||damping<0||output_limit<=0||integral_limit<0||rate_filter<0||
            weights[0]<=0||weights[1]<=0||weights[2]<=0||input_weight<=0||sliding_lambda<=0||sliding_gain<=0||boundary<=0||
            control_bandwidth<=0||observer_bandwidth<control_bandwidth||observer_bandwidth*dt>20||position_gain<=0||velocity_kp<=0||velocity_ki<0||velocity_kd<0||
            rate_limit<=0||position_limit<=0||delta_limit<=0||tolerance<=0||tolerance>.01||horizon<2||horizon>64||max_iterations<25||max_iterations>20000)
            throw std::invalid_argument("Controller parameters outside the declared domain");
    }
};
using Vector3=std::array<double,3>;
using Matrix3=std::array<Vector3,3>;
struct LinearPlant {
    Matrix3 a{};Vector3 b{};
    explicit LinearPlant(const AdvancedParameters& p) {
        const double decay=p.damping/p.mass;
        const double tail=std::exp(-decay*p.dt),tau=decay==0?p.dt:-std::expm1(-decay*p.dt)/decay;
        a[0]={1,tau,0};a[1]={0,tail,0};
        const double adt=decay*p.dt;
        b[0]=std::abs(adt)<1e-4?p.dt*p.dt/p.mass*(.5-adt/6+adt*adt/24-adt*adt*adt/120):(p.dt-tau)/p.damping;b[1]=tau/p.mass;
        if(p.kind==ControlKind::Lqi)a[2]={-p.dt,0,1};
    }
};
struct RiccatiDesign {
    Vector3 gain{};Matrix3 solution{};uint32_t iterations=0;double residual=0;
};
inline RiccatiDesign design_lqr(const AdvancedParameters& p) {
    p.validate();const LinearPlant plant(p);const int n=p.kind==ControlKind::Lqi?3:2;
    Matrix3 P{};for(int i=0;i<n;++i)P[i][i]=p.weights[i];
    RiccatiDesign result;
    for(uint32_t iteration=0;iteration<50000;++iteration) {
        Matrix3 pa{},next{};Vector3 pb{},btpa{};
        for(int i=0;i<n;++i)for(int j=0;j<n;++j){pb[i]+=P[i][j]*plant.b[j];for(int k=0;k<n;++k)pa[i][j]+=P[i][k]*plant.a[k][j];}
        double denominator=p.input_weight;
        for(int i=0;i<n;++i){denominator+=plant.b[i]*pb[i];for(int j=0;j<n;++j)btpa[j]+=plant.b[i]*pa[i][j];}
        if(!std::isfinite(denominator)||denominator<=0)throw std::runtime_error("Riccati solve is not positive definite");
        double difference=0,scale=1;
        for(int i=0;i<n;++i)for(int j=0;j<n;++j){
            next[i][j]=(i==j?p.weights[i]:0)-btpa[i]*btpa[j]/denominator;
            for(int k=0;k<n;++k)next[i][j]+=plant.a[k][i]*pa[k][j];
            if(!std::isfinite(next[i][j]))throw std::runtime_error("Riccati solve diverged");
            difference=std::max(difference,std::abs(next[i][j]-P[i][j]));scale=std::max(scale,std::abs(next[i][j]));
        }
        P=next;
        if(difference<=1e-11*scale){
            result.solution=P;result.iterations=iteration+1;result.residual=difference/scale;
            for(int i=0;i<n;++i)result.gain[i]=btpa[i]/denominator;
            // Cholesky certifies positive definite P; positive Q and the DARE
            // residual then provide a discrete Lyapunov stability certificate.
            Matrix3 l{};for(int i=0;i<n;++i)for(int j=0;j<=i;++j){double v=P[i][j];for(int k=0;k<j;++k)v-=l[i][k]*l[j][k];
                if(i==j){if(v<=0)throw std::runtime_error("Nonpositive Riccati solution");l[i][j]=std::sqrt(v);}else l[i][j]=v/l[j][j];}
            return result;
        }
    }
    throw std::runtime_error("Riccati solve did not converge; no gain installed");
}
struct AdvancedOutput {
    double error=0,rate=0,demand=0,applied=0,integral=0,sliding_surface=0,equivalent=0,switching=0,rate_reference=0;
    Vector3 observer{},gain{};
    double objective=0,primal_residual=0,dual_residual=0,constraint_margin=0;
    uint32_t iterations=0;bool saturated=false;
    std::vector<double> predicted_position,predicted_rate,predicted_input;
};
struct AdvancedState {
    bool initialized=false;uint64_t step=0;
    double previous_measurement=0,unwrapped=0,rate=0,integral=0;
    Vector3 observer{};
};
// MPC is implemented by the separately pinned OSQP adapter. Other controllers
// have no numerical-library dependency and can be checked independently.
AdvancedOutput solve_mpc(const AdvancedParameters&,double position_error,double rate,double previous_input);
class AdvancedController {
    AdvancedParameters p;
    RiccatiDesign design;
    AdvancedState state;
    double delta(double a,double b)const{return p.angular?std::remainder(a-b,6.2831853071795864769):a-b;}
public:
    explicit AdvancedController(AdvancedParameters parameters):p(parameters){p.validate();if(p.kind==ControlKind::Lqr||p.kind==ControlKind::Lqi)design=design_lqr(p);}
    const AdvancedParameters& parameters()const{return p;}
    const RiccatiDesign& linear_design()const{return design;}
    void reset(){state={};}
    void update(const AdvancedParameters& values,bool reset_state){
        values.validate();if(values.kind!=p.kind||values.angular!=p.angular||values.dt!=p.dt||values.horizon!=p.horizon||values.mass!=p.mass||values.damping!=p.damping)
            throw std::invalid_argument("Structural controller changes require a new experiment");
        AdvancedController candidate(values);candidate.state=reset_state?AdvancedState{}:state;
        candidate.state.integral=std::clamp(candidate.state.integral,-values.integral_limit,values.integral_limit);*this=std::move(candidate);
    }
    AdvancedOutput step(uint64_t step_index,double reference,double measurement,double actual_input){
        if(!std::isfinite(reference)||!std::isfinite(measurement)||!std::isfinite(actual_input))throw std::invalid_argument("Nonfinite controller input");
        if(state.initialized&&step_index<=state.step)throw std::invalid_argument("Stale controller input");
        auto next=state;AdvancedOutput result;result.error=delta(reference,measurement);
        const double raw=state.initialized?delta(measurement,state.previous_measurement)/p.dt:0;
        const double alpha=p.rate_filter==0?1:-std::expm1(-p.dt/p.rate_filter);
        next.rate+=alpha*(raw-next.rate);result.rate=next.rate;
        next.unwrapped=state.initialized?state.unwrapped+delta(measurement,state.previous_measurement):measurement;
        switch(p.kind){
        case ControlKind::Lqr:case ControlKind::Lqi:{
            const double integral=std::clamp(state.integral+result.error*p.dt,-p.integral_limit,p.integral_limit);
            const auto& k=design.gain;result.gain=k;
            auto control=[&](double z){return k[0]*result.error-k[1]*next.rate-k[2]*z+p.feedforward;};
            result.demand=control(state.integral);next.integral=integral;
            if((result.demand>p.output_limit&&-k[2]*result.error>0)||(result.demand<-p.output_limit&&-k[2]*result.error<0)){
                next.integral=state.integral;result.demand=control(next.integral);}
            result.iterations=design.iterations;break;}
        case ControlKind::Smc:
            result.sliding_surface=-next.rate+p.sliding_lambda*result.error;
            result.equivalent=(p.damping-p.mass*p.sliding_lambda)*next.rate;
            result.switching=p.mass*p.sliding_gain*std::clamp(result.sliding_surface/p.boundary,-1.0,1.0);
            result.demand=result.equivalent+result.switching+p.feedforward;break;
        case ControlKind::Ladrc:{
            if(!state.initialized)next.observer={next.unwrapped,0,0};
            else {
                const auto rhs=[&](const Vector3& z){const double e=z[0]-next.unwrapped,w=p.observer_bandwidth;
                    return Vector3{z[1]-3*w*e,z[2]+actual_input/p.mass-3*w*w*e,-w*w*w*e};};
                const int parts=std::max(1,static_cast<int>(std::ceil(p.observer_bandwidth*p.dt/.05)));const double h=p.dt/parts;
                for(int part=0;part<parts;++part){auto& z=next.observer;const auto a=rhs(z);Vector3 t{};
                    for(int i=0;i<3;++i)t[i]=z[i]+h*a[i]/2;const auto b=rhs(t);
                    for(int i=0;i<3;++i)t[i]=z[i]+h*b[i]/2;const auto c=rhs(t);
                    for(int i=0;i<3;++i)t[i]=z[i]+h*c[i];const auto d=rhs(t);
                    for(int i=0;i<3;++i)z[i]+=h*(a[i]+2*b[i]+2*c[i]+d[i])/6;
                }
            }
            const double target=next.unwrapped+result.error,w=p.control_bandwidth;
            result.demand=p.mass*(w*w*(target-next.observer[0])-2*w*next.observer[1]-next.observer[2])+p.feedforward;
            result.observer=next.observer;break;}
        case ControlKind::CascadePid:{
            result.rate_reference=std::clamp(p.position_gain*result.error,-p.rate_limit,p.rate_limit);
            const double ev=result.rate_reference-next.rate;
            const double integral=std::clamp(state.integral+p.velocity_ki*ev*p.dt,-p.integral_limit,p.integral_limit);
            const double common=p.velocity_kp*ev-p.velocity_kd*(next.rate-state.rate)/p.dt+p.feedforward;
            result.demand=common+integral;next.integral=integral;
            if((result.demand>p.output_limit&&ev>0)||(result.demand<-p.output_limit&&ev<0)){next.integral=state.integral;result.demand=common+next.integral;}break;}
        case ControlKind::Mpc:
            result=solve_mpc(p,-result.error,next.rate,actual_input);result.error=delta(reference,measurement);result.rate=next.rate;break;
        }
        result.integral=next.integral;result.applied=std::clamp(result.demand,-p.output_limit,p.output_limit);result.saturated=result.demand!=result.applied;
        for(double v:{result.error,result.rate,result.demand,result.applied,result.integral,result.sliding_surface,result.equivalent,result.switching,
            next.observer[0],next.observer[1],next.observer[2],result.objective,result.primal_residual,result.dual_residual,result.constraint_margin})
            if(!std::isfinite(v))throw std::runtime_error("Nonfinite advanced control result; state not committed");
        next.initialized=true;next.previous_measurement=measurement;next.step=step_index;state=next;return result;
    }
};
}
