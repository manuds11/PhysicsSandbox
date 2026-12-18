#include "Control/AsyncControlDesigner.h"

FAsyncControlDesigner::~FAsyncControlDesigner()
{
    Shutdown();
}

bool FAsyncControlDesigner::Initialize(EScenarioPreset ScenarioPreset)
{
    return ScenarioBuilder::InitializeScenario(
        DesignFullSys,
        DesignControlSys,
        ScenarioPreset
    );
}

bool FAsyncControlDesigner::LaunchLQRDesign(
    double Dt,
    const FSysState& XLinearization_Full,
    const Eigen::VectorXd& ULinearization,
    const TArray<FU_ExtForce>& U_ExtForces
)
{
    FScopedTimer Timer(AsyncControlDesignerTimingData.LaunchLQRDesign);

    if (LQRDesignTask.IsValid())
    {
        return false;
    }

    const double LaunchTime = FPlatformTime::Seconds();

    LQRDesignTask = UE::Tasks::Launch(
        UE_SOURCE_LOCATION,
        [this, Dt, XLinearization_Full, ULinearization, U_ExtForces, LaunchTime]()
        {
            FLQRDesignResult LqrResult;

            LqrResult.LaunchTime = LaunchTime;
            LqrResult.StartTime = FPlatformTime::Seconds();

            LqrResult.bSuccess = DesignControlSys.DesignLQRController(
                DesignFullSys,
                Dt,
                XLinearization_Full,
                ULinearization,
                U_ExtForces,
                LqrResult.Model
            );

            LqrResult.FinishTime = FPlatformTime::Seconds();

            return LqrResult;
        }
    );

    return true;
}

bool FAsyncControlDesigner::TryGetResult(FLQRDesignResult& OutLqrResult)
{
    FScopedTimer Timer(AsyncControlDesignerTimingData.TryGetResult);

    if (!LQRDesignTask.IsValid() || !LQRDesignTask.IsCompleted())
    {
        return false;
    }

    OutLqrResult = MoveTemp(LQRDesignTask.GetResult());

    LQRDesignTask = {};

    return true;
}

bool FAsyncControlDesigner::IsIdle() const
{
    return !LQRDesignTask.IsValid();
}

void FAsyncControlDesigner::Shutdown()
{
    if (LQRDesignTask.IsValid())
    {
        LQRDesignTask.Wait();

        LQRDesignTask = {};
    }
}

// -----------------------------------------------------------------------------
// Timing Recording
// -----------------------------------------------------------------------------

void FAsyncControlDesigner::RecordPublicationTiming(const FLQRDesignResult& LqrResult)
{
    const double PublicationTime = FPlatformTime::Seconds();

    AsyncControlDesignerTimingData.SchedulingLatency.Record(
        LqrResult.StartTime - LqrResult.LaunchTime
    );

    AsyncControlDesignerTimingData.TaskExecution.Record(
        LqrResult.FinishTime - LqrResult.StartTime
    );

    AsyncControlDesignerTimingData.PublicationLatency.Record(
        PublicationTime - LqrResult.FinishTime
    );

    AsyncControlDesignerTimingData.EndToEndLatency.Record(
        PublicationTime - LqrResult.LaunchTime
    );
}
