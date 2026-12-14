#include "advanced_control.h"
#include "osqp.h"
#include <memory>
#include <limits>

namespace ocean {
namespace {
struct Sparse {
    OSQPInt rows,cols;
    std::vector<std::vector<std::pair<OSQPInt,double>>> columns;
    std::vector<OSQPFloat> values;
    std::vector<OSQPInt> indices,pointers;
    OSQPCscMatrix matrix{};
    Sparse(int m,int n):rows(m),cols(n),columns(n){}
    void add(int row,int col,double value){if(value!=0)columns[col].push_back({row,value});}
    OSQPCscMatrix* build(){
        for(auto& column:columns){pointers.push_back(static_cast<OSQPInt>(values.size()));std::sort(column.begin(),column.end());
            for(auto entry:column){indices.push_back(entry.first);values.push_back(entry.second);}}
        pointers.push_back(static_cast<OSQPInt>(values.size()));
        OSQPCscMatrix_set_data(&matrix,rows,cols,static_cast<OSQPInt>(values.size()),values.data(),indices.data(),pointers.data());return &matrix;
    }
};
}
AdvancedOutput solve_mpc(const AdvancedParameters& p,double position_error,double rate,double previous_input){
    const int horizon=static_cast<int>(p.horizon),input_start=2*(horizon+1),n=input_start+horizon,m=6*horizon+2;
    Sparse cost(n,n),constraints(m,n);std::vector<OSQPFloat> q(n),lo(m),hi(m);
    const LinearPlant plant(p);
    for(int k=0;k<=horizon;++k)for(int axis=0;axis<2;++axis)cost.add(2*k+axis,2*k+axis,2*p.weights[axis]*(k==horizon?10:1));
    for(int k=0;k<horizon;++k){cost.add(input_start+k,input_start+k,2*p.input_weight);q[input_start+k]=-2*p.input_weight*p.feedforward;}
    constraints.add(0,0,1);lo[0]=hi[0]=position_error;
    constraints.add(1,1,1);lo[1]=hi[1]=rate;
    int row=2;
    for(int k=0;k<horizon;++k)for(int axis=0;axis<2;++axis){
        constraints.add(row,2*(k+1)+axis,1);
        for(int j=0;j<2;++j)constraints.add(row,2*k+j,-plant.a[axis][j]);
        constraints.add(row,input_start+k,-plant.b[axis]);++row;
    }
    for(int k=1;k<=horizon;++k)for(int axis=0;axis<2;++axis){constraints.add(row,2*k+axis,1);lo[row]=-(axis?p.rate_limit:p.position_limit);hi[row]=-lo[row];++row;}
    for(int k=0;k<horizon;++k){constraints.add(row,input_start+k,1);lo[row]=-p.output_limit;hi[row]=p.output_limit;++row;}
    for(int k=0;k<horizon;++k){constraints.add(row,input_start+k,1);if(k)constraints.add(row,input_start+k-1,-1);
        lo[row]=(k?0:previous_input)-p.delta_limit;hi[row]=(k?0:previous_input)+p.delta_limit;++row;}
    if(row!=m)throw std::logic_error("MPC constraint count mismatch");
    OSQPSettings settings{};osqp_set_default_settings(&settings);
    settings.verbose=0;settings.warm_starting=0;settings.polishing=1;settings.max_iter=static_cast<OSQPInt>(p.max_iterations);
    settings.eps_abs=p.tolerance;settings.eps_rel=p.tolerance;
    settings.adaptive_rho=OSQP_ADAPTIVE_RHO_UPDATE_ITERATIONS;settings.adaptive_rho_interval=25;
    OSQPSolver* raw=nullptr;
    const auto setup=osqp_setup(&raw,cost.build(),q.data(),constraints.build(),lo.data(),hi.data(),m,n,&settings);
    std::unique_ptr<OSQPSolver,decltype(&osqp_cleanup)> solver(raw,osqp_cleanup);
    if(setup||!solver)throw std::runtime_error("MPC setup failed: "+std::to_string(setup));
    const auto solve=osqp_solve(solver.get());
    if(solve||solver->info->status_val!=OSQP_SOLVED)
        throw std::runtime_error("MPC has no accepted solution; solver status="+std::to_string(solver->info->status_val));
    AdvancedOutput result;result.demand=solver->solution->x[input_start];result.iterations=static_cast<uint32_t>(solver->info->iter);
    result.objective=solver->info->obj_val;result.primal_residual=solver->info->prim_res;result.dual_residual=solver->info->dual_res;
    result.constraint_margin=std::numeric_limits<double>::infinity();
    for(int k=0;k<=horizon;++k){result.predicted_position.push_back(solver->solution->x[2*k]);result.predicted_rate.push_back(solver->solution->x[2*k+1]);}
    for(int k=0;k<horizon;++k){const double u=solver->solution->x[input_start+k];result.predicted_input.push_back(u);
        result.constraint_margin=std::min({result.constraint_margin,p.output_limit-std::abs(u),p.delta_limit-std::abs(u-(k?result.predicted_input[k-1]:previous_input)),
            p.position_limit-std::abs(result.predicted_position[k+1]),p.rate_limit-std::abs(result.predicted_rate[k+1])});}
    // Independently check the solved trajectory against the physical bounds and
    // dynamics. Never publish an unchecked last iterate as a successful command.
    const double tolerance=10*p.tolerance*(1+std::max({p.output_limit,p.position_limit,p.rate_limit}));
    if(result.constraint_margin < -tolerance)throw std::runtime_error("MPC returned an out-of-bounds solution");
    for(int k=0;k<horizon;++k)for(int axis=0;axis<2;++axis){
        const double predicted=plant.a[axis][0]*result.predicted_position[k]+plant.a[axis][1]*result.predicted_rate[k]+plant.b[axis]*result.predicted_input[k];
        if(std::abs(predicted-(axis?result.predicted_rate[k+1]:result.predicted_position[k+1]))>tolerance)
            throw std::runtime_error("MPC prediction violates its frozen model");
    }
    return result;
}
}
