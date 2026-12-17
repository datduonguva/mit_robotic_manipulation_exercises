#include <iostream>
#include "particle.h"
#include <memory>

#include <drake/systems/framework/framework_common.h>
#include <drake/systems/framework/vector_base.h>
#include <drake/systems/framework/diagram_builder.h>
#include <drake/systems/analysis/simulator.h>
#include <drake/systems/primitives/constant_vector_source.h>
#include <drake/systems/primitives/vector_log_sink.h>
#include <Eigen/Dense>

namespace particles {


f = vdot

v = xdot
template<typename T>
Particle<T>::Particle(){
    // declare input port
    this->DeclareInputPort(
        drake::systems::kUseDefaultName,
        drake::systems::kVectorValued,
        1
    );

    this->DeclareContinuousState(1, 1, 0); // what is this, number of q, v and z
    this->DeclareVectorOutputPort(
        drake::systems::kUseDefaultName,
        drake::systems::BasicVector<T>(2),
        &Particle::CopyStateOut
    );
}

template<typename T>
void Particle<T>::CopyStateOut(
    const drake::systems::Context<T>& context,
    drake::systems::BasicVector<T>* output
) const {
    const drake::systems::VectorBase<T>& continuous_state_vector =
        context.get_continuous_state_vector();
    // Write system output.
    output->set_value(continuous_state_vector.CopyToVector());
}

template<typename T>
void Particle<T>::DoCalcTimeDerivatives(
    const drake::systems::Context<T>& context,
    drake::systems::ContinuousState<T>* derivative
) const {
    // Get current state from context.
    const drake::systems::VectorBase<T>& continuous_state_vector =
      context.get_continuous_state_vector();
    // Obtain the structure we need to write into.
    drake::systems::VectorBase<T>& derivatives_vector =
      derivative->get_mutable_vector();

   // Get current input acceleration value.
    const drake::systems::BasicVector<T>* input_vector =
      this->EvalVectorInput(context, 0);

    // Set derivative (x_dot = v, and v_dot = a)
    derivatives_vector.SetAtIndex(0, continuous_state_vector.GetAtIndex(1));
    derivatives_vector.SetAtIndex(1, input_vector->GetAtIndex(0));
}

template class Particle<double>;


} //namespace particles

int main(){

    // create the builder
    drake::systems::DiagramBuilder<double> builder;

    // create the system
    auto * system = builder.AddSystem(std::make_unique<particles::Particle<double>>());

    // set the logger of states (this is pure pointer)
    auto * logger_ptr = drake::systems::LogVectorOutput<double>(
        system->get_output_port(0), &builder, 0.01
    );

    // set the force
    auto* acceleration_source =
        builder.AddSystem<drake::systems::ConstantVectorSource<double>>(
            Eigen::VectorXd::Constant(1, 1.0));
    builder.Connect(
        acceleration_source->get_output_port(),
        system->get_input_port(0));

    // create the diagram
    auto diagram_ptr = builder.Build();

    auto context_ptr = diagram_ptr->CreateDefaultContext();
    
    std::cout << "states: " << context_ptr->num_continuous_states() << "\n";

    context_ptr->SetContinuousState(Eigen::Vector2d(1.0, 2.0));

    drake::systems::Simulator<double> simulator(
        *diagram_ptr, std::move(context_ptr));

    simulator.AdvanceTo(10.0);

    const auto& log = logger_ptr->FindLog(simulator.get_context());
    const auto& times = log.sample_times();
    const auto& data = log.data();
    std::cout << "time\tq\tv\n";
    for (int i = 0; i < log.num_samples(); ++i) {
        std::cout << times[i] << '\t'
                  << data(0, i) << '\t'
                  << data(1, i) << '\n';
    }
}
