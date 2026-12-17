// Fill out your copyright notice in the Description page of Project Settings.

#include "Actors/MultiSystemsActor.h"

#include "Scenarios/ScenarioBuilder.h"

#include "Elements/PendulumRod.h"
#include "Elements/SpringDamper.h"

#include "Math/Units.h"

#include "Logging/PhysicsSandboxLog.h"

#include "DrawDebugHelpers.h"

#include "ThirdParty/EigenIncludes.h"

// =============================================================================
// Construction
// =============================================================================

AMultiSystemsActor::AMultiSystemsActor()
{
 	// Set this actor to call Tick() every frame. You can turn this off to improve performance if you don't need it.
	PrimaryActorTick.bCanEverTick = true;	
}

void AMultiSystemsActor::BeginPlay()
{
	Super::BeginPlay();

	// Scenario selection
	// ------------------------

	const EScenarioPreset ScenarioPreset =
		EScenarioPreset::Tirants_FixedBase_Mass3Only;

	// Plant initialization
	// ------------------------

	if (!ScenarioBuilder::InitializeScenario(
		PlantFullSys,
		PlantControlSys,
		ScenarioPreset
	))
	{
		UE_LOG(LogPhysicsSandbox, Error, TEXT("Plant initialization failed. Simulation disabled."));

		bIsSimulationRunning = false;
		SetActorTickEnabled(false);

		return;
	}


	// Control initialization
	// ------------------------

	if (PlantControlSys.GetNumControlChannels() > 0)
	{
		if (!PlantControlSys.InitializeLQRController(
			PlantFullSys,
			ControlDesignTimeStep,
			U_ExtForces
		))
		{
			UE_LOG(LogPhysicsSandbox, Error, TEXT("Initial LQR design failed. Simulation disabled."));

			bIsSimulationRunning = false;
			SetActorTickEnabled(false);

			return;
		}

		if (!AsyncControlDesigner.Initialize(ScenarioPreset))
		{
			UE_LOG(LogPhysicsSandbox, Error, TEXT("Design system initialization failed. Simulation disabled."));

			bIsSimulationRunning = false;
			SetActorTickEnabled(false);

			return;
		}
	}


	// Input
	// ------------------------

	if (APlayerController* PC = GetWorld()->GetFirstPlayerController())
	{
		EnableInput(PC);
	}

	if (InputComponent)
	{
		InputComponent->BindKey(
			EKeys::SpaceBar,
			IE_Pressed,
			this,
			&AMultiSystemsActor::StartStopSimulation
		);
	}


	// Display
	// ------------------------

	Display.Initialize(
		GetWorld(),
		&PlantFullSys,
		&PlantControlSys,
		VisualizationOffset,
		bDrawControlForces,
		ControlForceArrowScale,
		ControlForceArrowMaxLength
	);
}

void AMultiSystemsActor::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	bIsSimulationRunning = false;

	AsyncControlDesigner.Shutdown();

	Super::EndPlay(EndPlayReason);
}

void AMultiSystemsActor::StartStopSimulation()
{
	bIsSimulationRunning = !bIsSimulationRunning;

	/*if (bEnableCsvLogging)
	{
		if (bIsSimulationRunning)
		{
			CsvLogger.Reset();

			LogCurrentSample();
		}
		else
		{
			FlushCsvLog();
		}
	}*/
}

// -----------------------------------------------------------------------------
// Lifecycle
// -----------------------------------------------------------------------------

void AMultiSystemsActor::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

	if (bIsSimulationRunning)
	{
		RunSimFixedSteps(DeltaTime);
	}

	// Display
	// ------------------------

	Display.UpdateActorLocation(GetActorLocation());
	Display.DrawSystem();
	PrintInfo();
}


// Fixed step simulation
// -----------------------------------------------------------------------------

void AMultiSystemsActor::RunSimFixedSteps(double FrameDeltaTime)
{
	if (PhysicsFixedTimeStep <= 0.0 || FrameDeltaTime <= 0.0)
	{
		return;
	}

	SimuWallClockTime += FrameDeltaTime;
	FrameCount++;

	AverageDeltaTime +=
		(FrameDeltaTime - AverageDeltaTime)
		/ static_cast<double>(FrameCount);

	const double ClampedFrameDeltaTime =
		FMath::Min(FrameDeltaTime, MaxFrameDeltaTime);

	SimuTimeDebt += ClampedFrameDeltaTime;

	int32 SubStepCount = 0;

	while (
		SimuTimeDebt >= PhysicsFixedTimeStep
		&& SubStepCount < MaxSubSteps)
	{

		if (!RunPlant(PhysicsFixedTimeStep))
		{
			bIsSimulationRunning = false;
			break;
		}

		++FixedStepCount;
		SimuPhysicalTime += PhysicsFixedTimeStep;
		SimuTimeDebt -= PhysicsFixedTimeStep;
		++SubStepCount;

		/*if (benablecsvlogging)
		{
			logcurrentsample();
		}*/
	}

	LastSubStepCount = SubStepCount;

	if (SubStepCount >= MaxSubSteps)
	{
		SimuTimeDebt = FMath::Min(SimuTimeDebt, PhysicsFixedTimeStep);
	}

	SimulationDelay = SimuWallClockTime - SimuPhysicalTime;
}

bool AMultiSystemsActor::RunPlant(double Dt)
{
	FScopedTimer Timer(ActorTimingData.RunPlant);

	if (Dt <= 0.0)
	{
		return false;
	}

	// Control model update
	// ------------------------

	if (PlantControlSys.GetNumControlChannels() > 0)
	{
		UpdateLQRModel();
	}

	// Current state and control
	// ------------------------

	const FSysState X_k = PlantFullSys.BodiesToFullStateStruct();
	const Eigen::VectorXd U_Control = PlantControlSys.ComputeUControl(X_k, PlantFullSys.GetStateIndexMap());
	// Thread trials
	// const Eigen::VectorXdU_Control = Eigen::VectorXd::Zero(PlantControlSys.GetNumControlChannels());

	// Asynchronous control design
	// ------------------------

	if (PlantControlSys.GetNumControlChannels() > 0 && AsyncControlDesigner.IsIdle())
	{
		AsyncControlDesigner.LaunchLQRDesign(
			ControlDesignTimeStep,
			X_k,
			U_Control,
			U_ExtForces
		);
	}

	// Plant integration
	// ------------------------

	const Eigen::VectorXd Tau_FR = PlantControlSys.ComputeTau_FR(U_Control);

	FSysState X_kPlus1;
	return PlantFullSys.Step(Dt, X_k, Tau_FR, U_ExtForces, X_kPlus1);
}

void AMultiSystemsActor::UpdateLQRModel()
{
	FScopedTimer Timer(ActorTimingData.UpdateLQRModel);

	FLQRDesignResult LqrResult;

	if (!AsyncControlDesigner.TryGetResult(LqrResult))
	{
		return;
	}

	if (LqrResult.bSuccess)
	{
		PlantControlSys.SetActiveLQRModel(MoveTemp(LqrResult.Model));
	}
}

// -----------------------------------------------------------------------------
// HUD 
// ----------------------------------------------------------------------------

void AMultiSystemsActor::PrintInfo() const
{
	if (!GEngine)
	{
		return;
	}

	FString DebugText;

	DebugText +=
		TEXT("MULTI SYSTEMS\n");

	// =========================================================================
	// Input / camera info
	// =========================================================================

	const TCHAR* CameraMode =
		TEXT("Unknown");

	if (SimuCameraController)
	{
		CameraMode =
			SimuCameraController->IsUsing1AxisCamera()
			? TEXT("1Axis")
			: TEXT("Free");
	}

	DebugText += FString::Printf(
		TEXT(
			"SPACE Start/Stop | Camera C: %s\n"
		),
		CameraMode
	);

	// =========================================================================
	// Simulation time
	// =========================================================================

	const double RealTimeFactor =
		SimuWallClockTime > UE_SMALL_NUMBER
		? SimuPhysicalTime / SimuWallClockTime
		: 0.0;

	DebugText += FString::Printf(
		TEXT(
			"Sim time: %.2f s | Wall clock: %.2f s | Delay: %+.3f s | RTF: %.3f | FixedSteps: %llu | FixedDt: %.5f s\n"
			"AvgFrameDt: %.4f s | LastSubSteps: %d\n"
		),
		SimuPhysicalTime,
		SimuWallClockTime,
		SimulationDelay,
		RealTimeFactor,
		FixedStepCount,
		PhysicsFixedTimeStep,
		AverageDeltaTime,
		LastSubStepCount
	);

	// =========================================================================
	// Rod diagnostics
	// =========================================================================

	/*
	const TArray<FPendulumRod*>& RodSystemArray =
		PlantFullSys.GetRodSystemArray();

	const TArray<double>& RodSystemLambda =
		PlantFullSys.GetRodSystemLambdaVector();

	check(
		RodSystemArray.Num()
		== RodSystemLambda.Num()
	);

	for (int32 Rod_iIndex = 0; Rod_iIndex < RodSystemArray.Num(); ++Rod_iIndex)
	{
		const FPendulumRod* Rod_i =
			RodSystemArray[Rod_iIndex];

		if (!Rod_i)
		{
			continue;
		}

		const FInstantErrorData& InstantErrorData_i =
			Rod_i->GetInstantErrorData();

		const double Lambda_i =
			RodSystemLambda[Rod_iIndex];

		DebugText += FString::Printf(
			TEXT(
				"Rod %d | L Rel Error: %.3e | Radial Vel: %.3e m/s | Lambda: %.3e\n"
			),
			Rod_iIndex + 1,
			InstantErrorData_i.LengthRelError,
			InstantErrorData_i.RadialVelocityError,
			Lambda_i
		);
	}
	*/

	// =========================================================================
	// Energy balance
	// =========================================================================

	const FSystemEnergyBalance& Balance =
		PlantFullSys.GetEnergyBalance();

	const FSystemEnergyState& CurrentEnergyState =
		Balance.Current;

	const FConstraintCorrectionEnergyDiagnostics& CorrectionBalance =
		PlantFullSys.GetCorrectionEnergyDiagnostics();

	const double EnergyResidual =
		Balance.EnergyResidualSinceStart();

	const double EnergyResidualExcludingCorrections =
		EnergyResidual - CorrectionBalance.AccumulatedProjectionEnergy();

	DebugText += FString::Printf(
		TEXT(
			"\nENERGY BALANCE\n"
			"Initial Mech: %.4f J | Mechanical: %.4f J | Delta Mech: %+.4f J | Dissipated: %.4f J\n"
			"Control Work: %+.4f J | Accum Correction: %+.4f J\n" //  | External Work: Disabled
			"Energy Residual: %+.6f J | Residual Excl. Corrections: %+.6f J\n"
		),
		Balance.Initial.Mechanical(),
		CurrentEnergyState.Mechanical(),
		Balance.MechanicalVariationSinceStart(),
		CurrentEnergyState.TotalDissipated,

		CurrentEnergyState.TotalControlWork,
		CorrectionBalance.AccumulatedProjectionEnergy(),

		EnergyResidual,
		EnergyResidualExcludingCorrections
	);

	// =========================================================================
	// Energy components
	// =========================================================================

	/*
	DebugText += FString::Printf(
		TEXT(
			"\nENERGY COMPONENTS\n"
			"Kinetic: %.6f J | Gravitational: %.6f J | Elastic: %.6f J\n"
		),
		CurrentEnergyState.Kinetic,
		CurrentEnergyState.Gravitational,
		CurrentEnergyState.Elastic
	);
	*/

	// =========================================================================
	// Current step energy increments
	// =========================================================================

	/*
	const FDeltaEnergy& IntegrationBalance =
		PlantFullSys.GetIntegrationEnergy();

	DebugText += FString::Printf(
		TEXT(
			"\nSTEP ENERGY INCREMENTS\n"
			"Integration: %+.6f J | Vel1: %+.6f J | Pos: %+.6f J | Vel2: %+.6f J | "
			"Total Correction: %+.6f J | Total Step: %+.6f J\n"
		),
		IntegrationBalance.DeltaMechanical(),
		CorrectionBalance.InitialVelocityProjection.DeltaMechanical(),
		CorrectionBalance.PositionProjection.DeltaMechanical(),
		CorrectionBalance.FinalVelocityProjection.DeltaMechanical(),
		CorrectionBalance.StepProjectionEnergyIncrement(),
		IntegrationBalance.DeltaMechanical()
			+ CorrectionBalance.StepProjectionEnergyIncrement()
	);
	*/

	// =========================================================================
	// Detailed accumulated correction energy
	// =========================================================================

	/*
	DebugText += FString::Printf(
		TEXT(
			"\nACCUMULATED CORRECTION ENERGY\n"
			"Vel1: %+.6f J | Pos: %+.6f J | Vel2: %+.6f J | Total: %+.6f J\n"
		),
		CorrectionBalance.AccumulatedInitialVelocity.Mechanical(),
		CorrectionBalance.AccumulatedPosition.Mechanical(),
		CorrectionBalance.AccumulatedFinalVelocity.Mechanical(),
		CorrectionBalance.AccumulatedProjectionEnergy()
	);
	*/

	// =========================================================================
	// LQR design timing - To be implemented
	// =========================================================================

	/*
	DebugText += FString::Printf(
		TEXT(
			"\nLQR DESIGN\n"
			"Kernel: %.3f ms | A: %.3f ms | B: %.3f ms | Controllability: %.3f ms | "
			"DARE: %.3f ms | K: %.3f ms | Total: %.3f ms\n"
		),
		...
	);
	*/

	const FColor TextColor =
		bIsSimulationRunning
		? FColor::Green
		: FColor::Red;

	GEngine->AddOnScreenDebugMessage(
		0,
		0.0f,
		TextColor,
		DebugText
	);
}