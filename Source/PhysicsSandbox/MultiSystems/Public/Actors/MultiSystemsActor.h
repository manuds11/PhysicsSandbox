// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "Simulation/FullSys.h"
#include "Simulation/Timer.h"
#include "Control/ControlSys.h"
#include "Actors/SimuCameraController.h"
#include "Display/Display.h"

#include "Tasks/Task.h"

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "MultiSystemsActor.generated.h"

class ASimuCameraController;
enum class EScenarioPreset : uint8;

UCLASS()
class PHYSICSSANDBOX_API AMultiSystemsActor : public AActor
{
	GENERATED_BODY()
	
public:	
	// Sets default values for this actor's properties
	AMultiSystemsActor();

protected:
	// Called when the game starts or when spawned
	virtual void BeginPlay() override;

public:	
	// Called every frame
	virtual void Tick(float DeltaTime) override;

private:
	// Plant
	// ------------------------
	FFullSys PlantFullSys;
	FControlSys PlantControlSys;

	// Control design
	// ------------------------
	FFullSys DesignFullSys;
	FControlSys DesignControlSys;

	// External forces
	// ------------------------
	TArray<FU_ExtForce> U_ExtForces;

	FMultiSysDisplay Display;

	// Timing
	FTimingStats RunPlantTiming;

	// =========================
	// Scenario initialization
	// =========================

	template<typename TSystem>
	bool InitializeSystem(
		FFullSys& FullSys,
		FControlSys& ControlSys,
		typename TSystem::EGeometryPreset GeometryPreset,
		typename TSystem::EActuationPreset ActuationPreset,
		typename TSystem::EStatePreset InitialStatePreset,
		typename TSystem::EStatePreset TargetStatePreset
	);

	bool InitializeScenario(
		FFullSys& FullSys,
		FControlSys& ControlSys,
		EScenarioPreset Preset
	);

	// =========================
	// Camera Control Instance
	// =========================
	UPROPERTY(
		EditInstanceOnly,
		Category = "Camera"
	)
	ASimuCameraController* SimuCameraController =
		nullptr;

	// =========================
	// Simulation options
	// =========================

	UPROPERTY(EditAnywhere, Category = "Simulation")
	bool bIsSimulationRunning = false;
	
	// =========================
	// Tick Simulation variables
	// =========================
	UPROPERTY(EditAnywhere, Category = "Simulation|Timing")
	double PhysicsFixedTimeStep = 1.0 / 240.0;
	UPROPERTY(EditAnywhere, Category = "Control")
	double ControlDesignTimeStep = 1.0 / 60.0;

	UPROPERTY(EditAnywhere, Category = "Simulation|Timing")
	int32 MaxSubSteps = 128;

	UPROPERTY(EditAnywhere, Category = "Simulation|Timing")
	double MaxFrameDeltaTime = 0.1;
	
	double SimuWallClockTime = 0.0;
	double SimuPhysicalTime = 0.0;
	double AverageDeltaTime = 0.0;

	double SimuTimeDebt = 0.0;
	double SimulationDelay = 0.0;

	int64 FrameCount = 0;
	int32 LastSubStepCount = 0;
	uint64 FixedStepCount = 0;

	// =========================
	// Display
	// =========================
	UPROPERTY(EditAnywhere, Category = "Visualization")
	FVector VisualizationOffset = FVector(-100.0, 0.0, 250.0); // in cm

	UPROPERTY(EditAnywhere, Category = "Visualization|Control")
	bool bDrawControlForces = true;

	UPROPERTY(EditAnywhere, Category = "Visualization|Control")
	double ControlForceArrowScale = 10.0; // cm / N

	UPROPERTY(EditAnywhere, Category = "Visualization|Control")
	double ControlForceArrowMaxLength = 250.0; // cm

	void StartStopSimulation();

	void RunSimFixedSteps(double FrameDeltaTime);
	bool RunPlant(double Dt);

	void PrintInfo() const;
};
