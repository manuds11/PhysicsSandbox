#include "Scenarios/ScenarioBuilder.h"
#include "Simulation/FullSys.h"
#include "Control/ControlSys.h"

#include "Scenarios/TriplePendulum.h"
#include "Scenarios/TriplePendulumWithTirants.h"
#include "Scenarios/DoubleSpringDoublePendulum.h"

#include "Logging/PhysicsSandboxLog.h"


// =============================================================================
// System initialization
// =============================================================================
namespace
{
    template<typename TSystem>
    bool InitializeSystem(
        FFullSys& FullSys,
        FControlSys& ControlSys,
        typename TSystem::EGeometryPreset GeometryPreset,
        typename TSystem::EActuationPreset ActuationPreset,
        typename TSystem::EStatePreset InitialStatePreset,
        typename TSystem::EStatePreset TargetStatePreset
    )
    {
        // System construction
        // ------------------------

        TSystem System;

        System.BuildSystem(
            GeometryPreset,
            ActuationPreset,
            FullSys,
            ControlSys
        );

        // Physical initialization
        // ------------------------

        const FSysState X_Initial_Full = TSystem::BuildStatePreset(InitialStatePreset);

        FullSys.SetXState2Bodies(X_Initial_Full);
        FullSys.Initialize();

        // Control allocation
        // ------------------------

        if (!ControlSys.InitializeControlAllocation(FullSys))
        {
            UE_LOG(LogPhysicsSandbox, Error, TEXT("Failed to initialize control allocation."));
            return false;
        }

        // Control target
        // ------------------------

        if (ControlSys.GetNumControlChannels() == 0)
        {
            return true;
        }

        const FSysState XTarget_Full = TSystem::BuildStatePreset(TargetStatePreset);
        const Eigen::VectorXd UTarget = Eigen::VectorXd::Zero(ControlSys.GetNumControlChannels());

        ControlSys.SetControlTarget(XTarget_Full, UTarget);

        return true;
    }
}

// =============================================================================
// Scenario initialization
// =============================================================================

bool ScenarioBuilder::InitializeScenario(
    FFullSys& FullSys,
    FControlSys& ControlSys,
    EScenarioPreset Preset
)
{
    // Alternative: custom system configuration
    // ------------------------

    /*
    using FScenarioSystem = FTriplePendulumWithTirants;

    return InitializeSystem<FScenarioSystem>(
        FullSys,
        ControlSys,
        FScenarioSystem::EGeometryPreset::SlidingBase,
        FScenarioSystem::EActuationPreset::NoActuation,
        FScenarioSystem::EStatePreset::StrongRight,
        FScenarioSystem::EStatePreset::VerticalEquilibrium
    );
    */

    switch (Preset)
    {

        // Triple pendulum
        // ------------------------

    case EScenarioPreset::TriplePendulum_Passive:
    {
        using FScenarioSystem = FTriplePendulum;

        return InitializeSystem<FScenarioSystem>(
            FullSys,
            ControlSys,
            FScenarioSystem::EGeometryPreset::StandardGeometry,
            FScenarioSystem::EActuationPreset::NoActuation,
            FScenarioSystem::EStatePreset::StrongRight,
            FScenarioSystem::EStatePreset::VerticalEquilibrium
        );
    }

    case EScenarioPreset::TriplePendulum_BaseOnly:
    {
        using FScenarioSystem = FTriplePendulum;

        return InitializeSystem<FScenarioSystem>(
            FullSys,
            ControlSys,
            FScenarioSystem::EGeometryPreset::StandardGeometry,
            FScenarioSystem::EActuationPreset::BaseOnly,
            FScenarioSystem::EStatePreset::ModerateLeft,
            FScenarioSystem::EStatePreset::VerticalEquilibrium
        );
    }

    case EScenarioPreset::TriplePendulum_BaseAndMass2:
    {
        using FScenarioSystem = FTriplePendulum;

        return InitializeSystem<FScenarioSystem>(
            FullSys,
            ControlSys,
            FScenarioSystem::EGeometryPreset::StandardGeometry,
            FScenarioSystem::EActuationPreset::BaseAndMass2,
            FScenarioSystem::EStatePreset::StrongRight,
            FScenarioSystem::EStatePreset::VerticalEquilibrium
        );
    }


    // Triple pendulum with tirants - Fixed base
    // ------------------------

    case EScenarioPreset::Tirants_FixedBase_Passive:
    {
        using FScenarioSystem = FTriplePendulumWithTirants;

        return InitializeSystem<FScenarioSystem>(
            FullSys,
            ControlSys,
            FScenarioSystem::EGeometryPreset::FixedBase,
            FScenarioSystem::EActuationPreset::NoActuation,
            FScenarioSystem::EStatePreset::ModerateLeft,
            FScenarioSystem::EStatePreset::VerticalEquilibrium
        );
    }

    case EScenarioPreset::Tirants_FixedBase_Mass1Only:
    {
        using FScenarioSystem = FTriplePendulumWithTirants;

        return InitializeSystem<FScenarioSystem>(
            FullSys,
            ControlSys,
            FScenarioSystem::EGeometryPreset::FixedBase,
            FScenarioSystem::EActuationPreset::Mass1Only,
            FScenarioSystem::EStatePreset::ModerateLeft,
            FScenarioSystem::EStatePreset::VerticalEquilibrium
        );
    }

    case EScenarioPreset::Tirants_FixedBase_Mass3Only:
    {
        using FScenarioSystem = FTriplePendulumWithTirants;

        return InitializeSystem<FScenarioSystem>(
            FullSys,
            ControlSys,
            FScenarioSystem::EGeometryPreset::FixedBase,
            FScenarioSystem::EActuationPreset::Mass3Only,
            FScenarioSystem::EStatePreset::ModerateLeft,
            FScenarioSystem::EStatePreset::VerticalEquilibrium
        );
    }


    // Triple pendulum with tirants - Sliding base
    // ------------------------

    case EScenarioPreset::Tirants_SlidingBase_Passive:
    {
        using FScenarioSystem = FTriplePendulumWithTirants;

        return InitializeSystem<FScenarioSystem>(
            FullSys,
            ControlSys,
            FScenarioSystem::EGeometryPreset::SlidingBase,
            FScenarioSystem::EActuationPreset::NoActuation,
            FScenarioSystem::EStatePreset::StrongRight,
            FScenarioSystem::EStatePreset::VerticalEquilibrium
        );
    }

    case EScenarioPreset::Tirants_SlidingBase_BaseOnly:
    {
        using FScenarioSystem = FTriplePendulumWithTirants;

        return InitializeSystem<FScenarioSystem>(
            FullSys,
            ControlSys,
            FScenarioSystem::EGeometryPreset::SlidingBase,
            FScenarioSystem::EActuationPreset::BaseOnly,
            FScenarioSystem::EStatePreset::SlightLeft,
            FScenarioSystem::EStatePreset::VerticalEquilibrium
        );
    }

    case EScenarioPreset::Tirants_SlidingBase_BaseAndMass1:
    {
        using FScenarioSystem = FTriplePendulumWithTirants;

        return InitializeSystem<FScenarioSystem>(
            FullSys,
            ControlSys,
            FScenarioSystem::EGeometryPreset::SlidingBase,
            FScenarioSystem::EActuationPreset::BaseAndMass1,
            FScenarioSystem::EStatePreset::StrongRight,
            FScenarioSystem::EStatePreset::VerticalEquilibrium
        );
    }


    // Double spring double pendulum
    // ------------------------

    case EScenarioPreset::DoubleSpring_Normal:
    {
        using FScenarioSystem = FDoubleSpringDoublePendulum;

        return InitializeSystem<FScenarioSystem>(
            FullSys,
            ControlSys,
            FScenarioSystem::EGeometryPreset::StandardGeometry,
            FScenarioSystem::EActuationPreset::NoActuation,
            FScenarioSystem::EStatePreset::Normal,
            FScenarioSystem::EStatePreset::Normal
        );
    }

    case EScenarioPreset::DoubleSpring_HighEnergy:
    {
        using FScenarioSystem = FDoubleSpringDoublePendulum;

        return InitializeSystem<FScenarioSystem>(
            FullSys,
            ControlSys,
            FScenarioSystem::EGeometryPreset::StandardGeometry,
            FScenarioSystem::EActuationPreset::NoActuation,
            FScenarioSystem::EStatePreset::HighEnergyRight,
            FScenarioSystem::EStatePreset::Normal
        );
    }


    // Invalid scenario
    // ------------------------

    default:
    {
        UE_LOG(LogPhysicsSandbox, Error, TEXT("Invalid scenario preset."));

        return false;
    }

    }
}