#pragma once

#include "Simulation/FullSys.h"
#include "Control/ControlSys.h"
#include "Scenarios/ScenarioBuilder.h"

#include "Tasks/Task.h"
#include "Simulation/Timer.h"

struct FAsyncControlDesignerTimingData
{
    FTimingStats LaunchLQRDesign;
    FTimingStats TryGetResult;

    FTimingStats SchedulingLatency;
    FTimingStats TaskExecution;
    FTimingStats PublicationLatency;
    FTimingStats EndToEndLatency;
};

struct FLQRDesignResult
{
    bool bSuccess = false;
    FLQRDesign Model;

    double LaunchTime = 0.0;
    double StartTime = 0.0;
    double FinishTime = 0.0;
};


class FAsyncControlDesigner
{
public:

    ~FAsyncControlDesigner();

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

    // Timing
    // ------------------------

    void RecordPublicationTiming(const FLQRDesignResult& LqrResult);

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