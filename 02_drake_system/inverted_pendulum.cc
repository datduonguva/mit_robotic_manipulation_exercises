/// @file
/// C++ inverted pendulum implementation, verified against the Python version.

#include <iostream>
#include <cmath>
#include <limits>

#include "inverted_pendulum.h"
#include <memory>

#include <drake/systems/framework/framework_common.h>
#include <drake/systems/framework/vector_base.h>
#include <drake/systems/framework/diagram_builder.h>
#include <drake/systems/analysis/simulator.h>
#include <drake/systems/primitives/constant_vector_source.h>
#include <drake/systems/primitives/vector_log_sink.h>
#include <drake/geometry/meshcat_animation.h>
#include <drake/geometry/meshcat.h>
#include <Eigen/Dense>



namespace exercises {

// def
InvertedPendulum::InvertedPendulum(){
    // declare input port
    this->DeclareInputPort(
        drake::systems::kUseDefaultName,
        drake::systems::kVectorValued,
        1
    );
    // states
    this->DeclareContinuousState(1, 1, 0); // what is this, number of q, v and z

    // output
    this->DeclareVectorOutputPort(
        drake::systems::kUseDefaultName,
        drake::systems::BasicVector<double>(2),
        &InvertedPendulum::CopyStateOut
    );
}

void InvertedPendulum::CopyStateOut(
    const drake::systems::Context<double>& context,
    drake::systems::BasicVector<double>* output
) const {
    const drake::systems::VectorBase<double>& continuous_state_vector =
        context.get_continuous_state_vector();
    // Write system output.
    output->set_value(continuous_state_vector.CopyToVector());
}

void InvertedPendulum::DoCalcTimeDerivatives(
    const drake::systems::Context<double>& context,
    drake::systems::ContinuousState<double>* derivative
) const {
    // Get current state from context.
    const drake::systems::VectorBase<double>& continuous_state_vector =
      context.get_continuous_state_vector();

    // Obtain the structure we need to write into.
    drake::systems::VectorBase<double>& derivatives_vector =
      derivative->get_mutable_vector();

   // Get current input acceleration value.
    const drake::systems::BasicVector<double>* input_vector =
      this->EvalVectorInput(context, 0);

    // Set derivative
    double theta = continuous_state_vector.GetAtIndex(0);
    double omega = continuous_state_vector.GetAtIndex(1);
    double torque = input_vector->GetAtIndex(0);

    // theta_dot = from previous step
    derivatives_vector.SetAtIndex(0, omega);

    // omega dot = -(g/l)sin(theta) + u/ml^2
    
    double alpha = (
        - (this->g /this->l) * std::sin(theta) + 
        torque / this->m / this->l / this->l
    );
    derivatives_vector.SetAtIndex(1, alpha);
}



} //namespace exercises

int main(){
    // create the builder
    drake::systems::DiagramBuilder<double> builder;

    // create the system
    auto * system = builder.AddSystem(std::make_unique<exercises::InvertedPendulum>());

    // set the logger of states (this is pure pointer)
    auto * logger_ptr = drake::systems::LogVectorOutput<double>(
        system->get_output_port(0), &builder, 0.01
    );

    // set the force
    auto* acceleration_source =
        builder.AddSystem<drake::systems::ConstantVectorSource<double>>(
            Eigen::VectorXd::Constant(1, 0.0));
    builder.Connect(
        acceleration_source->get_output_port(),
        system->get_input_port(0));

    // create the diagram
    auto diagram_ptr = builder.Build();

    auto context_ptr = diagram_ptr->CreateDefaultContext();
    
    std::cout << "states: " << context_ptr->num_continuous_states() << "\n";

    context_ptr->SetContinuousState(Eigen::Vector2d(0.15, 0.0));

    drake::systems::Simulator<double> simulator(
        *diagram_ptr, std::move(context_ptr));

    simulator.AdvanceTo(2.5);

    const auto& log = logger_ptr->FindLog(simulator.get_context());
    const auto& times = log.sample_times();
    const auto& data = log.data();

    drake::geometry::Meshcat meshcat;
    meshcat.Set2dRenderMode(
        drake::math::RigidTransformd(Eigen::Vector3d{0, -1, 0}),
        -1.2, 1.2, -1.2, 0.2
    );
    constexpr double kLength = 1.0;
    meshcat.SetObject("pendulum/rod", drake::geometry::Cylinder(0.025, kLength),
                      drake::geometry::Rgba(0.1, 0.25, 0.9, 1.0));
    meshcat.SetObject("pendulum/bob", drake::geometry::Sphere(0.1),
                      drake::geometry::Rgba(0.9, 0.1, 0.1, 1.0));
    meshcat.SetObject("pendulum/pivot", drake::geometry::Sphere(0.06),
                      drake::geometry::Rgba(0.2, 0.2, 0.2, 1.0));

    std::cout << "time\tq\tv\n";

    drake::geometry::MeshcatAnimation animation(100.0);
    animation.set_loop_mode(
        drake::geometry::MeshcatAnimation::LoopMode::kLoopRepeat);
    animation.set_repetitions(std::numeric_limits<int>::max());
    animation.set_autoplay(true);

    for (int i = 0; i < log.num_samples(); ++i) {
        const double theta = data(0, i);
        const int frame = animation.frame(times[i]);
        std::cout << times[i] << '\t'
                  << theta << '\t'
                  << data(1, i) << '\n';
        animation.SetTransform(
            frame, "pendulum/rod",
            drake::math::RigidTransformd(
                drake::math::RotationMatrixd::MakeYRotation(-theta),
                Eigen::Vector3d{0, 0, -kLength / 2}));
        animation.SetTransform(
            frame, "pendulum/bob",
            drake::math::RigidTransformd(Eigen::Vector3d{
                kLength * std::sin(theta), 0, -kLength * std::cos(theta)}));
    }

    meshcat.SetAnimation(animation);
    meshcat.Flush();
    std::cout << meshcat.web_url() << std::endl;
    std::cin.get();
}
