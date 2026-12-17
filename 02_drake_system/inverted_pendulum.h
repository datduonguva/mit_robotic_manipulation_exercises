#include <iostream>
#include <cmath>

#include <drake/systems/analysis/simulator.h>
#include <drake/systems/framework/basic_vector.h>
#include <drake/systems/framework/context.h>
#include <drake/systems/framework/continuous_state.h>
#include <drake/systems/framework/leaf_system.h>

namespace exercises {

class InvertedPendulum: public drake::systems::LeafSystem<double>{
public:
    DRAKE_NO_COPY_NO_MOVE_NO_ASSIGN(InvertedPendulum);
    InvertedPendulum();

private:
    double m = 1.0;
    double l = 1.0;
    double g = 9.81;

    void DoCalcTimeDerivatives(
        const drake::systems::Context<double>& context,
        drake::systems::ContinuousState<double> * derivatives
    ) const override;

    void CopyStateOut(
        const drake::systems::Context<double>& context,
        drake::systems::BasicVector<double> * outptu
    ) const;
};


} //namespace exercises
