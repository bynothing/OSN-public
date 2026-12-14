#include "oceansim_kernel.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
void check(bool ok,const char* message) {if(!ok)throw std::runtime_error(message);}
void near(double a,double b,double tolerance=1e-10) {check(std::isfinite(a)&&std::abs(a-b)<=tolerance,"Independent model reference mismatch");}
void ok(int status) {check(status==OSN_OK,"Native model call failed");}
OsnConfig configuration(double dt=.01) {
    OsnConfig p{};
    p.abi_version=OSN_ABI_VERSION;p.schema_version=OSN_SCHEMA_VERSION;p.step_seconds=dt;
    p.mass_kg=100;p.volume_m3=.1;p.density_kg_m3=1000;p.gravity_m_s2=9.81;
    p.initial_orientation_wxyz[0]=1;
    for(size_t i=0;i<3;++i){p.inertia_cg_kg_m2[i]=20;p.region_extents_m[i]=2000;}
    for(auto& limit:p.command_limits)limit=100;
    p.linear_speed_limit_m_s=100;p.angular_speed_limit_rad_s=100;
    return p;
}
struct Model {
    OsnHandle handle{};
    Model(const OsnConfig& p,uint32_t mode,const double* current=nullptr) {
        ok(osn_create(OSN_ABI_VERSION,&handle));
        OsnModelOptions options{1,mode,{0,0,0}};
        if(current)std::copy(current,current+3,options.initial_current_ned_m_s);
        ok(osn_initialize_model(handle,&p,sizeof(p),&options,sizeof(options)));
    }
    ~Model(){osn_destroy(handle);}
    OsnState state()const{OsnState s{};ok(osn_get_state(handle,&s,sizeof(s)));return s;}
    int advance(size_t axis,double force,const OsnEnvironmentInput* water=nullptr) {
        OsnInput input{};input.schema_version=OSN_SCHEMA_VERSION;input.target_step=state().step_index+1;input.force_moment[axis]=force;
        return water?osn_step_environment(handle,&input,sizeof(input),water,sizeof(*water)):osn_step(handle,&input,sizeof(input));
    }
    int advance_field(size_t axis,double force,const OsnEnvironmentInput& water,const OsnFieldInput& field) {
        OsnInput input{};input.schema_version=OSN_SCHEMA_VERSION;input.target_step=state().step_index+1;input.force_moment[axis]=force;
        return osn_step_field(handle,&input,sizeof(input),&water,sizeof(water),&field,sizeof(field));
    }
};
void reduced_mass() {
    auto p=configuration();p.added_mass[2*6+2]=50;p.added_mass[2]=p.added_mass[12]=20;
    Model depth(p,OSN_MODEL_DEPTH);
    for(int i=0;i<100;++i)ok(depth.advance(2,10));
    auto s=depth.state();near(s.velocity_body[2],10.0/150);near(s.position_ned_m[2],5.0/150);
    for(size_t i=0;i<6;++i)if(i!=2)near(s.velocity_body[i],0);
    check(depth.advance(0,1)==OSN_INVALID_COMMAND,"Inactive actuator was silently ignored");
    Model full(p,OSN_MODEL_SIX_DOF);
    ok(full.advance(2,10));
    check(std::abs(full.state().velocity_body[0])>1e-5,"Coupled six-DOF reference was unexpectedly constrained");
}
void planes() {
    auto p=configuration();
    Model heading(p,OSN_MODEL_HEADING);
    for(int i=0;i<100;++i)ok(heading.advance(5,1));
    near(heading.state().euler_rpy_rad[2],.025);near(heading.state().velocity_body[5],.05);
    p.initial_orientation_wxyz[0]=p.initial_orientation_wxyz[3]=std::sqrt(.5);
    Model horizontal(p,OSN_MODEL_HORIZONTAL);
    for(int i=0;i<100;++i)ok(horizontal.advance(0,10));
    near(horizontal.state().position_ned_m[0],0);near(horizontal.state().position_ned_m[1],.05);near(horizontal.state().position_ned_m[2],0);
    p.initial_orientation_wxyz[0]=std::cos(.2);p.initial_orientation_wxyz[3]=0;p.initial_orientation_wxyz[2]=std::sin(.2);
    Model vertical(p,OSN_MODEL_VERTICAL);
    for(int i=0;i<100;++i)ok(vertical.advance(0,10));
    near(vertical.state().position_ned_m[0],.05*std::cos(.4));near(vertical.state().position_ned_m[1],0);near(vertical.state().position_ned_m[2],-.05*std::sin(.4));
    OsnHandle handle{};ok(osn_create(OSN_ABI_VERSION,&handle));
    OsnModelOptions options{1,OSN_MODEL_HORIZONTAL,{0,0,0}};
    check(osn_initialize_model(handle,&p,sizeof(p),&options,sizeof(options))==OSN_INVALID_CONFIG,"Tilted horizontal-plane initialization was accepted");
    osn_destroy(handle);
}
void current_analytic() {
    auto p=configuration();p.linear_damping[14]=20;
    const double water[]={0,0,2};Model depth(p,OSN_MODEL_DEPTH,water);
    for(int i=0;i<500;++i)ok(depth.advance(2,0));
    near(depth.state().velocity_body[2],2*(1-std::exp(-1.0)));
    near(depth.state().position_ned_m[2],2*(5-(1-std::exp(-1.0))/.2));
    auto ramp_config=configuration();ramp_config.added_mass[14]=50;
    Model ramp(ramp_config,OSN_MODEL_DEPTH);
    OsnEnvironmentInput input{1,0,{0,0,0},{0,0,1},{0,0,0,0,0,0}};
    ok(ramp.advance(2,0,&input));
    for(int i=1;i<300;++i)ok(ramp.advance(2,0));
    near(ramp.state().velocity_body[2],1);near(ramp.state().position_ned_m[2],1.5);near(ramp.state().acceleration_body[2],1.0/3);
}
void current_rotation() {
    auto p=configuration();p.added_mass[0]=20;p.added_mass[7]=40;p.added_mass[14]=60;p.initial_velocity_body[5]=.3;
    const double water[]={2,0,0};Model model(p,OSN_MODEL_SIX_DOF,water);
    // At yaw=0: omega x (MA vc) - MA(omega x vc) = [0,-12,0].
    near(model.state().acceleration_body[1],-12.0/140);
    p.initial_velocity_body[5]=0;p.initial_velocity_body[0]=2;
    for(size_t i=0;i<6;++i)p.linear_damping[i*6+i]=20;
    Model drift(p,OSN_MODEL_SIX_DOF,water);
    for(int i=0;i<200;++i)ok(drift.advance(0,0));
    near(drift.state().position_ned_m[0],4);near(drift.state().velocity_body[0],2);
    for(size_t i=1;i<6;++i)near(drift.state().velocity_body[i],0);
}
void environment_failure() {
    auto p=configuration();p.linear_damping[14]=20;
    const double water[]={0,0,1};Model model(p,OSN_MODEL_DEPTH,water);
    const auto initial=model.state();
    OsnEnvironmentInput input{1,0,{0,0,10},{0,0,1},{0,0,1e12,0,0,0}};
    check(model.advance(2,0,&input)==OSN_OUT_OF_BOUNDS,"Unbounded environment did not fail");
    auto final=model.state();near(final.position_ned_m[2],initial.position_ned_m[2]);near(final.acceleration_body[2],initial.acceleration_body[2]);
    check(final.step_index==0,"Rejected integration consumed a step");
}
OsnState rotating_flow(double dt) {
    auto p=configuration(dt);p.added_mass[0]=20;p.added_mass[7]=40;p.added_mass[14]=60;p.initial_velocity_body[5]=.3;
    const double water[]={2,.5,0};Model model(p,OSN_MODEL_HORIZONTAL,water);
    const int count=static_cast<int>(std::round(2/dt));
    for(int i=0;i<count;++i)ok(model.advance(0,0));
    return model.state();
}
void convergence() {
    auto coarse=rotating_flow(.04),medium=rotating_flow(.02),fine=rotating_flow(.01),reference=rotating_flow(.0025);
    const auto error=[&](const OsnState& s) {double e=0;for(size_t i=0;i<3;++i)e+=std::pow(s.position_ned_m[i]-reference.position_ned_m[i],2);return std::sqrt(e);};
    check(error(coarse)>error(medium)*12 && error(medium)>error(fine)*12,"Relative-current integration lost fourth-order convergence");
}
// Local linear field (osn_step_field).
// With no flag set a field step is the plain environment step, bit for bit, and a field never leaks into later steps.
void field_off() {
    auto p=configuration();p.added_mass[0]=20;p.added_mass[7]=40;p.added_mass[14]=60;
    for(size_t i=0;i<6;++i)p.linear_damping[i*6+i]=15;
    const double water[]={.3,-.2,.1};
    Model plain(p,OSN_MODEL_SIX_DOF,water),fielded(p,OSN_MODEL_SIX_DOF,water);
    for(int i=0;i<300;++i) {
        const double t=i*.01;
        OsnEnvironmentInput input{1,0,{.3*std::cos(.5*t),-.2,.1},{-.15*std::sin(.5*t),0,0},{1,0,0,0,0,.2}};
        OsnFieldInput ignored{1,0,{7,-3,11},{.1,.2,.3,.4,.5,.6,.7,.8,.9},1234,5};      // no flag: none of this may matter
        ok(plain.advance(i%6,5,&input));ok(fielded.advance_field(i%6,5,input,ignored));
        const auto a=plain.state(),b=fielded.state();
        check(std::memcmp(&a,&b,sizeof(a))==0,"A field step without flags differs from the environment step");
    }
    auto q=configuration();
    Model body(q,OSN_MODEL_DEPTH);
    OsnEnvironmentInput still{1,0,{0,0,0},{0,0,0},{0,0,0,0,0,0}};
    OsnFieldInput heavy{1,OSN_FIELD_DENSITY,{0,0,0},{0,0,0,0,0,0,0,0,0},2000,0};
    ok(body.advance_field(2,0,still,heavy));
    check(body.state().acceleration_body[2]<-9,"Doubling the local density did not double the buoyancy");
    ok(body.advance(2,0,&still));
    near(body.state().acceleration_body[2],0);                 // back to the configured density: neutrally buoyant again
}
// Steady shear, north current = g * east. A body coasting east sees the current at its position grow linearly in time,
// which the gradient form and the uniform-current-with-rate form describe identically within a step.
void field_gradient() {
    auto p=configuration();p.linear_damping[0]=20;p.added_mass[0]=20;p.added_mass[7]=20;p.initial_velocity_body[1]=.4;p.initial_position_ned_m[1]=5;   // equal surge and sway added mass: no Munk moment, the heading stays
    const double shear=.1;
    const double start[]={shear*5,0,0};
    Model gradient(p,OSN_MODEL_SIX_DOF,start),uniform(p,OSN_MODEL_SIX_DOF,start);
    for(int i=0;i<300;++i) {
        const auto g=gradient.state(),u=uniform.state();
        OsnEnvironmentInput at_origin{1,0,{shear*g.position_ned_m[1],0,0},{0,0,0},{0,0,0,0,0,0}};
        OsnFieldInput field{1,OSN_FIELD_GRADIENT,{g.position_ned_m[0],g.position_ned_m[1],g.position_ned_m[2]},{0,shear,0,0,0,0,0,0,0},0,0};
        ok(gradient.advance_field(0,0,at_origin,field));
        OsnEnvironmentInput ramp{1,0,{shear*u.position_ned_m[1],0,0},{shear*.4,0,0},{0,0,0,0,0,0}};
        ok(uniform.advance(0,0,&ramp));
    }
    const auto g=gradient.state(),u=uniform.state();
    near(g.position_ned_m[1],5+.4*3);near(g.velocity_body[1],.4);
    for(size_t i=0;i<3;++i){near(g.position_ned_m[i],u.position_ned_m[i],1e-12);near(g.velocity_body[i],u.velocity_body[i],1e-12);}
    check(g.velocity_body[0]>.1 && g.velocity_body[0]<shear*g.position_ned_m[1],"The body did not follow the growing current");
    // A body that moves with the water along a streamline feels nothing.
    auto r=configuration();r.linear_damping[0]=20;r.initial_velocity_body[0]=.5;r.initial_position_ned_m[1]=5;
    Model drifting(r,OSN_MODEL_SIX_DOF,start);
    for(int i=0;i<200;++i) {
        const auto s=drifting.state();
        OsnEnvironmentInput at_origin{1,0,{shear*s.position_ned_m[1],0,0},{0,0,0},{0,0,0,0,0,0}};
        OsnFieldInput field{1,OSN_FIELD_GRADIENT,{s.position_ned_m[0],s.position_ned_m[1],s.position_ned_m[2]},{0,shear,0,0,0,0,0,0,0},0,0};
        ok(drifting.advance_field(0,0,at_origin,field));
    }
    near(drifting.state().velocity_body[0],.5);near(drifting.state().position_ned_m[0],1.0);near(drifting.state().position_ned_m[1],5);
}
// Stable stratification: density = 1000 + 2 (z - 10). A body neutrally buoyant at 10 m and released 1 m deeper
// oscillates about 10 m with omega^2 = gamma V g / m.
void field_density() {
    auto p=configuration();p.initial_position_ned_m[2]=11;
    Model body(p,OSN_MODEL_DEPTH);
    const double gamma=2,omega=std::sqrt(gamma*.1*9.81/100);
    OsnEnvironmentInput still{1,0,{0,0,0},{0,0,0},{0,0,0,0,0,0}};
    const int steps=2000;
    for(int i=0;i<steps;++i) {
        const double z=body.state().position_ned_m[2];
        OsnFieldInput field{1,OSN_FIELD_DENSITY,{0,0,z},{0,0,0,0,0,0,0,0,0},1000+gamma*(z-10),gamma};
        ok(body.advance_field(2,0,still,field));
        if(i==0)near(body.state().acceleration_body[2],-omega*omega*(body.state().position_ned_m[2]-10),1e-12);
    }
    const double t=steps*.01;
    near(body.state().position_ned_m[2],10+std::cos(omega*t),1e-8);near(body.state().velocity_body[2],-omega*std::sin(omega*t),1e-8);
    for(int i=0;i<3;++i)near(body.state().position_ned_m[i==2?0:i],0);
}
// A neutrally buoyant body in uniformly accelerating water. With the force of the displaced water it follows the
// water exactly; without it only the added mass pulls (the existing current_analytic case: a third of the acceleration).
void field_acceleration() {
    auto p=configuration();p.added_mass[14]=50;
    Model body(p,OSN_MODEL_DEPTH);
    for(int i=0;i<300;++i) {
        OsnEnvironmentInput water{1,0,{0,0,i*.01},{0,0,1},{0,0,0,0,0,0}};
        OsnFieldInput field{1,OSN_FIELD_FLUID_ACCELERATION,{0,0,0},{0,0,0,0,0,0,0,0,0},0,0};
        ok(body.advance_field(2,0,water,field));
    }
    near(body.state().velocity_body[2],3);near(body.state().position_ned_m[2],4.5);near(body.state().acceleration_body[2],1);
    // With a local density twice the configured one the displaced water weighs twice as much: (200 + 50) / 150.
    Model dense(p,OSN_MODEL_DEPTH);
    OsnEnvironmentInput water{1,0,{0,0,0},{0,0,1},{0,0,0,0,0,0}};
    OsnFieldInput both{1,OSN_FIELD_FLUID_ACCELERATION|OSN_FIELD_DENSITY,{0,0,0},{0,0,0,0,0,0,0,0,0},2000,0};
    ok(dense.advance_field(2,0,water,both));
    near(dense.state().acceleration_body[2],(200.0+50.0-9.81*100)/150,1e-9);       // displaced-water force, added mass, and the extra buoyancy
}
void field_invalid() {
    auto p=configuration();p.linear_damping[14]=20;
    Model model(p,OSN_MODEL_DEPTH);
    OsnEnvironmentInput water{1,0,{0,0,0},{0,0,0},{0,0,0,0,0,0}};
    OsnFieldInput field{1,0,{0,0,0},{0,0,0,0,0,0,0,0,0},1000,0};
    auto bad=field;bad.version=2;check(model.advance_field(2,1,water,bad)==OSN_INVALID_COMMAND,"Unknown field version was accepted");
    bad=field;bad.flags=8;check(model.advance_field(2,1,water,bad)==OSN_INVALID_COMMAND,"Unknown field flag was accepted");
    bad=field;bad.current_gradient_per_s[4]=std::nan("");check(model.advance_field(2,1,water,bad)==OSN_INVALID_COMMAND,"Nonfinite gradient was accepted");
    bad=field;bad.flags=OSN_FIELD_DENSITY;bad.density_kg_m3=0;check(model.advance_field(2,1,water,bad)==OSN_INVALID_COMMAND,"Zero density was accepted");
    OsnInput input{};input.schema_version=OSN_SCHEMA_VERSION;input.target_step=1;
    check(osn_step_field(model.handle,&input,sizeof(input),&water,sizeof(water),&field,sizeof(field)-1)==OSN_INVALID_ARGUMENT,"Wrong field size was accepted");
    check(osn_step_field(model.handle,&input,sizeof(input),&water,sizeof(water),nullptr,sizeof(field))==OSN_INVALID_ARGUMENT,"Missing field was accepted");
    check(model.state().step_index==0,"A rejected field step consumed a step");
    ok(model.advance_field(2,1,water,field));check(model.state().step_index==1,"A valid field step after rejections failed");
    OsnHandle handle{};ok(osn_create(OSN_ABI_VERSION,&handle));ok(osn_initialize(handle,&p,sizeof(p)));
    check(osn_step_field(handle,&input,sizeof(input),&water,sizeof(water),&field,sizeof(field))==OSN_INVALID_COMMAND,"A field step without the model extension was accepted");
    osn_destroy(handle);
}
// Cross-flow strips. A hull at rest along north, 3 m long, in an east current that grows northward at S per second:
// the strips ahead of the origin are pushed east, those behind west; the net force is zero and the yaw moment is
// density Cd d S^2 L^4 / 64 for a continuous hull, times (1 - 2 / N^2) for N strips taken at their midpoints.
OsnStripModel hull(uint32_t count,double length=3,double width=.25,double drag=1.2) {
    OsnStripModel strips{};strips.version=1;strips.count=count;strips.drag_coefficient=drag;
    for(uint32_t i=0;i<count;++i){strips.station_x_m[i]=-length/2+(i+.5)*length/count;strips.width_m[i]=width;strips.length_m[i]=length/count;}
    return strips;
}
void strip_moment() {
    auto p=configuration();
    const double shear=.08,exact=1000*1.2*.25*shear*shear*81/64;
    OsnEnvironmentInput still{1,0,{0,0,0},{0,0,0},{0,0,0,0,0,0}};
    OsnFieldInput field{1,OSN_FIELD_GRADIENT,{0,0,0},{0,0,0,shear,0,0,0,0,0},0,0};          // d(east current) / d(north)
    // Hold the body with the opposite of the hand-calculated moment and it stays at rest: the moment is that, to rounding.
    for(const uint32_t count:{24u,48u}) {
        Model held(p,OSN_MODEL_SIX_DOF);
        const auto strips=hull(count);
        ok(osn_set_strips(held.handle,&strips,sizeof(strips)));
        for(int i=0;i<50;++i)ok(held.advance_field(5,-exact*(1-2.0/(count*count)),still,field));
        near(held.state().velocity_body[5],0,1e-12);near(held.state().euler_rpy_rad[2],0,1e-12);
        near(held.state().velocity_body[1],0,1e-12);near(held.state().velocity_body[2],0,1e-12);
    }
    // Left free it starts to turn bow-east (positive yaw), at first with moment / yaw inertia.
    Model free_body(p,OSN_MODEL_SIX_DOF);
    const auto strips=hull(24);
    ok(osn_set_strips(free_body.handle,&strips,sizeof(strips)));
    ok(free_body.advance_field(0,0,still,field));
    near(free_body.state().velocity_body[5],exact*(1-2.0/(24*24))/20*.01,exact/20*.01*.03);
    // The reverse shear turns it the other way; a hull lying east feels no difference along its length from this gradient.
    Model reversed(p,OSN_MODEL_SIX_DOF);
    ok(osn_set_strips(reversed.handle,&strips,sizeof(strips)));
    OsnFieldInput opposite=field;opposite.current_gradient_per_s[3]=-shear;
    for(int i=0;i<50;++i)ok(reversed.advance_field(5,exact*(1-2.0/(24*24)),still,opposite));
    near(reversed.state().velocity_body[5],0,1e-12);
    auto east=configuration();east.initial_orientation_wxyz[0]=east.initial_orientation_wxyz[3]=std::sqrt(.5);
    Model across(east,OSN_MODEL_SIX_DOF);
    ok(osn_set_strips(across.handle,&strips,sizeof(strips)));
    for(int i=0;i<50;++i)ok(across.advance_field(0,0,still,field));
    near(across.state().velocity_body[5],0,1e-12);
}
// In uniform flow the strips add exactly nothing: with and without them the states are identical bit for bit.
void strip_uniform() {
    auto p=configuration();p.linear_damping[0]=20;p.linear_damping[7]=40;p.quadratic_damping[7]=60;p.linear_damping[35]=5;p.added_mass[0]=10;p.added_mass[7]=30;
    p.initial_velocity_body[0]=.8;p.initial_velocity_body[1]=.1;p.initial_velocity_body[5]=.1;
    const double start[]={.3,-.2,0};
    Model with(p,OSN_MODEL_SIX_DOF,start),without(p,OSN_MODEL_SIX_DOF,start);
    const auto strips=hull(16);
    ok(osn_set_strips(with.handle,&strips,sizeof(strips)));
    OsnEnvironmentInput water{1,0,{.3,-.2,0},{0,0,0},{0,0,0,0,0,0}};
    OsnFieldInput none{1,0,{0,0,0},{0,0,0,0,0,0,0,0,0},0,0},zero{1,OSN_FIELD_GRADIENT,{0,0,0},{0,0,0,0,0,0,0,0,0},0,0};
    for(int i=0;i<300;++i) {
        ok(with.advance_field(0,5,water,i%2?none:zero));       // no gradient flag, or a zero gradient
        ok(without.advance(0,5,&water));
    }
    const auto a=with.state(),b=without.state();
    check(std::memcmp(a.velocity_body,b.velocity_body,sizeof(a.velocity_body))==0 && std::memcmp(a.position_ned_m,b.position_ned_m,sizeof(a.position_ned_m))==0 &&
        std::memcmp(a.orientation_wxyz,b.orientation_wxyz,sizeof(a.orientation_wxyz))==0,"Strips changed a run in uniform flow");
    check(std::abs(a.velocity_body[5])>1e-3,"The uniform-flow case did not exercise the yaw motion");
    // Turned off again (count 0) they are gone in shear as well.
    OsnStripModel off{};off.version=1;
    ok(osn_set_strips(with.handle,&off,sizeof(off)));
    OsnFieldInput shear{1,OSN_FIELD_GRADIENT,{0,0,0},{0,0,0,.1,0,0,0,0,0},0,0};
    ok(with.advance_field(0,5,water,shear));ok(without.advance_field(0,5,water,shear));
    check(std::memcmp(with.state().velocity_body,without.state().velocity_body,sizeof(a.velocity_body))==0,"Strips with count 0 still acted");
}
void strip_invalid() {
    auto p=configuration();
    Model model(p,OSN_MODEL_SIX_DOF);
    const auto good=hull(8);
    auto bad=good;bad.version=2;check(osn_set_strips(model.handle,&bad,sizeof(bad))==OSN_INVALID_CONFIG,"Unknown strip version was accepted");
    bad=good;bad.count=OSN_MAX_STRIPS+1;check(osn_set_strips(model.handle,&bad,sizeof(bad))==OSN_INVALID_CONFIG,"Too many strips were accepted");
    bad=good;bad.width_m[3]=0;check(osn_set_strips(model.handle,&bad,sizeof(bad))==OSN_INVALID_CONFIG,"A strip without width was accepted");
    bad=good;bad.length_m[7]=-1;check(osn_set_strips(model.handle,&bad,sizeof(bad))==OSN_INVALID_CONFIG,"A strip with negative length was accepted");
    bad=good;bad.station_x_m[0]=std::nan("");check(osn_set_strips(model.handle,&bad,sizeof(bad))==OSN_INVALID_CONFIG,"A nonfinite station was accepted");
    bad=good;bad.drag_coefficient=-1;check(osn_set_strips(model.handle,&bad,sizeof(bad))==OSN_INVALID_CONFIG,"A negative drag coefficient was accepted");
    check(osn_set_strips(model.handle,&good,sizeof(good)-1)==OSN_INVALID_ARGUMENT,"Wrong strip model size was accepted");
    check(osn_set_strips(model.handle,nullptr,sizeof(good))==OSN_INVALID_ARGUMENT,"Missing strip model was accepted");
    check(osn_set_strips(0,&good,sizeof(good))==OSN_INVALID_HANDLE,"Strips were set on an unknown handle");
    OsnHandle plain{};ok(osn_create(OSN_ABI_VERSION,&plain));
    check(osn_set_strips(plain,&good,sizeof(good))==OSN_INVALID_STATE,"Strips were set before initialization");
    ok(osn_initialize(plain,&p,sizeof(p)));
    check(osn_set_strips(plain,&good,sizeof(good))==OSN_INVALID_STATE,"Strips were set without the model extension");
    osn_destroy(plain);
    ok(osn_set_strips(model.handle,&good,sizeof(good)));
}
}
int main(int argc,char** argv) {
    try {
        check(argc==2,"Select a model test");const std::string name=argv[1];
        if(name=="reduced_mass")reduced_mass();else if(name=="planes")planes();else if(name=="current_analytic")current_analytic();
        else if(name=="current_rotation")current_rotation();else if(name=="environment_failure")environment_failure();
        else if(name=="current_convergence")convergence();
        else if(name=="field_off")field_off();else if(name=="field_gradient")field_gradient();else if(name=="field_density")field_density();
        else if(name=="field_acceleration")field_acceleration();else if(name=="field_invalid")field_invalid();
        else if(name=="strip_moment")strip_moment();else if(name=="strip_uniform")strip_uniform();else if(name=="strip_invalid")strip_invalid();
        else throw std::runtime_error("Unknown test");
        std::cout<<"PASS "<<name<<'\n';return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
