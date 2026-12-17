#pragma once

#include "Simulation/FullSys.h"
#include "Control/ControlSys.h"
#include "Scenarios/ScenarioBuilder.h"
#include "Tasks/Task.h"

struct FAsyncControlDesignerTimingData
{
    FTimingStats LaunchLQRDesign;
};

struct FLQRDesignResult
{
    bool bSuccess = false;
    FLQRDesign Model;
};


class FAsyncControlDesigner
{
public:

    bool Initialize(EScenarioPreset ScenarioPreset);

    bool LaunchLQRDesign(
        double Dt,
        const FSysState& XLinearization_Full,
        const Eigen::VectorXd& ULinearization,
        const TArray<FU_ExtForce>& U_ExtForces
    );

    bool TryGetResult(FLQRDesignResult& OutLqrResult);

    bool IsIdle() const;

    void Shutdown();

private:
    FAsyncControlDesignerTimingData AsyncControlDesignerTimingData;

    // Design systems
    // ------------------------
    FFullSys DesignFullSys;
    FControlSys DesignControlSys;

    // Asynchronous execution
    // ------------------------
    UE::Tasks::TTask<FLQRDesignResult> LQRDesignTask;

    
};