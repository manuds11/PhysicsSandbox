#include "Simulation/RodSys.h"

#include "Elements/PendulumRod.h"
#include "Math/DenseLinearSolver.h"

// -----------------------------------------------------------------------------
// Public API
// -----------------------------------------------------------------------------

void FRodSys::BuildEmptyStructure(
	const TArray<TUniquePtr<ISysElement>>& Elements
)
{
	CollectRods(
		Elements
	);

	const int32 NumRods =
		RodSystemArray.Num();

	ARodSysMatrix.SetNumZeroed(
		NumRods * NumRods
	);

	ForceBVector.SetNumZeroed(
		NumRods
	);

	LambdaVector.SetNumZeroed(
		NumRods
	);

	VelocityBVector.SetNumZeroed(
		NumRods
	);

	ImpulseEtaVector.SetNumZeroed(
		NumRods
	);

	PositionBVector.SetNumZeroed(
		NumRods
	);

	PositionMuVector.SetNumZeroed(
		NumRods
	);
}

void FRodSys::InitializeRodStates(
	const TArray<FBody>& Bodies
)
{
	UpdateRodStates(Bodies);
}

bool FRodSys::RunConstraintForces(
	TArray<FBody>& Bodies
)
{
	FScopedTimer Timer(RodSysTimingData.RunConstraintForces);
	
	ForcesSysUpdate(
		Bodies
	);

	if (!SolveLambdaForce())
	{
		return false;
	}

	ApplyAllForces(
		Bodies
	);

	return true;
}

// -----------------------------------------------------------------------------
// Private Helpers
// -----------------------------------------------------------------------------

bool FRodSys::RunConstraintCorrections(
	TArray<FBody>& Bodies,
	TFunctionRef<FSystemEnergyState()> ComputeEnergy,
	bool bRecordEnergyDiagnostics
)
{
	FScopedTimer Timer(RodSysTimingData.RunConstraintCorrections);

	if (bRecordEnergyDiagnostics)
	{
		CorrectionEnergyDiagnostics.InitialVelocityProjection = FDeltaEnergy{};
		CorrectionEnergyDiagnostics.PositionProjection = FDeltaEnergy{};
		CorrectionEnergyDiagnostics.FinalVelocityProjection = FDeltaEnergy{};
	}

	// Initial velocity projection
	// -----------------------------------------------------------------------------
	if (bEnableVelocityCorrection1)
	{
		if (bRecordEnergyDiagnostics)
		{
			CorrectionEnergyDiagnostics.InitialVelocityProjection.Before = ComputeEnergy();
		}

		ImpulseCorrectionSysUpdate(Bodies);

		if (!SolveEtaVelCorrection())
		{
			return false;
		}

		ApplyAllVelocityProjections(Bodies);

		if (bRecordEnergyDiagnostics)
		{
			CorrectionEnergyDiagnostics.InitialVelocityProjection.After = ComputeEnergy();
		}
	}

	// Position projection
	// -----------------------------------------------------------------------------
	if (bEnablePositionCorrection)
	{
		if (bRecordEnergyDiagnostics)
		{
			CorrectionEnergyDiagnostics.PositionProjection.Before = ComputeEnergy();
		}

		for (int32 Iteration = 0; Iteration < MaxPositionCorrectionIterations; ++Iteration)
		{
			PosCorrectionSysUpdate(Bodies);

			if (!SolveMuPosCorrection())
			{
				return false;
			}

			ApplyAllPositionProjections(Bodies);
			UpdateRodStates(Bodies);

			const double MaxPositionError = ComputeMaxPositionConstraintError();

			if (!FMath::IsFinite(MaxPositionError))
			{
				return false;
			}

			if (MaxPositionError <= PositionCorrectionTolerance)
			{
				break;
			}
		}

		if (bRecordEnergyDiagnostics)
		{
			CorrectionEnergyDiagnostics.PositionProjection.After = ComputeEnergy();
		}
	}

	// Final velocity projection
	// -----------------------------------------------------------------------------
	if (bEnableVelocityCorrection2)
	{
		if (bRecordEnergyDiagnostics)
		{
			CorrectionEnergyDiagnostics.FinalVelocityProjection.Before = ComputeEnergy();
		}

		ImpulseCorrectionSysUpdate(Bodies);

		if (!SolveEtaVelCorrection())
		{
			return false;
		}

		ApplyAllVelocityProjections(Bodies);

		if (bRecordEnergyDiagnostics)
		{
			CorrectionEnergyDiagnostics.FinalVelocityProjection.After = ComputeEnergy();
		}
	}
	
	UpdateRodStates(Bodies);

	if (bRecordEnergyDiagnostics)
	{
		CorrectionEnergyDiagnostics.AccumulateStepEnergy();
	}

	return true;
}

void FRodSys::UpdateStatisticalErrorData()
{
	for (FPendulumRod* PendulumRod : RodSystemArray)
	{
		check(PendulumRod);

		PendulumRod->UpdateStatisticalErrorData();
	}
}

// -----------------------------------------------------------------------------
// Rod collection and Jacobians
// -----------------------------------------------------------------------------

void FRodSys::CollectRods(
	const TArray<TUniquePtr<ISysElement>>& Elements
)
{
	RodSystemArray.Reset();

	for (const TUniquePtr<ISysElement>& Element : Elements)
	{
		check(Element);

		if (
			Element->GetElementType()
			!= ESysElementType::PendulumRod
			)
		{
			continue;
		}

		FPendulumRod* PendulumRod =
			static_cast<FPendulumRod*>(
				Element.Get()
				);

		check(PendulumRod);

		RodSystemArray.Add(
			PendulumRod
		);
	}
}

void FRodSys::UpdateRodStates(
	const TArray<FBody>& Bodies
)
{
	for (FPendulumRod* PendulumRod : RodSystemArray)
	{
		check(PendulumRod);

		PendulumRod->UpdateRodState(Bodies);

		PendulumRod->ComputeInstantErrorData();
	}
}

// -----------------------------------------------------------------------------
// Pipeline Organisers
// -----------------------------------------------------------------------------

void FRodSys::ForcesSysUpdate(
	const TArray<FBody>& Bodies
)
{
	if (RodSystemArray.IsEmpty())
	{
		return;
	}

	const int32 NumRods = RodSystemArray.Num();

	check(
		ARodSysMatrix.Num() == NumRods * NumRods
	);

	check(
		ForceBVector.Num() == NumRods
	);

	check(
		LambdaVector.Num() == NumRods
	);

	for (double& Value : ARodSysMatrix)
	{
		Value = 0.0;
	}

	for (double& Value : ForceBVector)
	{
		Value = 0.0;
	}

	for (double& Value : LambdaVector)
	{
		Value = 0.0;
	}

	UpdateRodStates(Bodies);

	UpdateAMatrix(Bodies);

	UpdateForceBVector(Bodies);
}

void FRodSys::ImpulseCorrectionSysUpdate(
	const TArray<FBody>& Bodies
)
{
	if (RodSystemArray.IsEmpty())
	{
		return;
	}

	const int32 NumRods =
		RodSystemArray.Num();

	check(
		ARodSysMatrix.Num() == NumRods * NumRods
	);

	check(
		VelocityBVector.Num() == NumRods
	);

	check(
		ImpulseEtaVector.Num() == NumRods
	);

	for (double& Value : ARodSysMatrix)
	{
		Value = 0.0;
	}

	for (double& Value : VelocityBVector)
	{
		Value = 0.0;
	}

	for (double& Value : ImpulseEtaVector)
	{
		Value = 0.0;
	}

	UpdateRodStates(
		Bodies
	);

	UpdateAMatrix(
		Bodies
	);

	UpdateVelocityBVector();
}

void FRodSys::PosCorrectionSysUpdate(
	const TArray<FBody>& Bodies
)
{
	if (RodSystemArray.IsEmpty())
	{
		return;
	}

	const int32 NumRods =
		RodSystemArray.Num();

	check(
		ARodSysMatrix.Num()
		== NumRods * NumRods
	);

	check(
		PositionBVector.Num()
		== NumRods
	);

	check(
		PositionMuVector.Num()
		== NumRods
	);

	for (double& Value : ARodSysMatrix)
	{
		Value = 0.0;
	}

	for (double& Value : PositionBVector)
	{
		Value = 0.0;
	}

	for (double& Value : PositionMuVector)
	{
		Value = 0.0;
	}

	UpdateRodStates(Bodies);

	UpdateAMatrix(Bodies);

	UpdatePositionBVector();
}

// -----------------------------------------------------------------------------
// Solvers
// -----------------------------------------------------------------------------


bool FRodSys::SolveLambdaForce()
{
	if (RodSystemArray.IsEmpty())
	{
		return true;
	}

	const bool bSolved =
		DenseLinearSolver::Solve(
			ARodSysMatrix,
			ForceBVector,
			LambdaVector
		);

	ensureMsgf(
		bSolved,
		TEXT(
			"DenseLinearSolver failed "
			"in RodSys force solve."
		)
	);

	return bSolved;
}

bool FRodSys::SolveEtaVelCorrection()
{
	if (RodSystemArray.IsEmpty())
	{
		return true;
	}

	const bool bSolved =
		DenseLinearSolver::Solve(
			ARodSysMatrix,
			VelocityBVector,
			ImpulseEtaVector
		);

	ensureMsgf(
		bSolved,
		TEXT(
			"DenseLinearSolver failed "
			"in RodSys velocity correction."
		)
	);

	return bSolved;
}

bool FRodSys::SolveMuPosCorrection()
{
	if (RodSystemArray.IsEmpty())
	{
		return true;
	}

	const bool bSolved =
		DenseLinearSolver::Solve(
			ARodSysMatrix,
			PositionBVector,
			PositionMuVector
		);

	ensureMsgf(
		bSolved,
		TEXT(
			"DenseLinearSolver failed "
			"in RodSys position correction."
		)
	);

	return bSolved;
}

// -----------------------------------------------------------------------------
// Force Application in bodies
// -----------------------------------------------------------------------------


void FRodSys::ApplyAllForces(
	TArray<FBody>& Bodies
)
{
	if (RodSystemArray.IsEmpty())
	{
		return;
	}

	const int32 NumRods = RodSystemArray.Num();

	check(
		LambdaVector.Num() == NumRods
	);

	for (
		int32 Rod_iIndex = 0;
		Rod_iIndex < NumRods;
		++Rod_iIndex
		)
	{
		FPendulumRod* Rod_i =
			RodSystemArray[Rod_iIndex];

		check(Rod_i);

		const double Lambda_i =
			LambdaVector[Rod_iIndex];

		Rod_i->UpdateConstraintForces(
			Lambda_i
		);

		Rod_i->ApplyForces(
			Bodies
		);
	}
}

void FRodSys::ApplyAllVelocityProjections(
	TArray<FBody>& Bodies
)
{
	if (RodSystemArray.IsEmpty())
	{
		return;
	}

	const int32 NumRods =
		RodSystemArray.Num();

	check(
		ImpulseEtaVector.Num()
		== NumRods
	);

	for (
		int32 Rod_iIndex = 0;
		Rod_iIndex < NumRods;
		++Rod_iIndex
		)
	{
		FPendulumRod* Rod_i =
			RodSystemArray[Rod_iIndex];

		check(Rod_i);

		const double ImpulseEta_i =
			ImpulseEtaVector[Rod_iIndex];

		Rod_i->UpdateConstraintImpulses(
			ImpulseEta_i
		);

		Rod_i->ApplyImpulses2Bodies(
			Bodies
		);
	}
}

void FRodSys::ApplyAllPositionProjections(
	TArray<FBody>& Bodies
)
{
	const int32 NumRods =
		RodSystemArray.Num();

	check(
		PositionMuVector.Num()
		== NumRods
	);

	for (
		int32 Rod_iIndex = 0;
		Rod_iIndex < NumRods;
		++Rod_iIndex
		)
	{
		FPendulumRod* Rod_i =
			RodSystemArray[Rod_iIndex];

		check(Rod_i);

		const double Mu_i =
			PositionMuVector[Rod_iIndex];

		Rod_i->UpdatePositionCorrections(
			Mu_i
		);
	}

	for (FPendulumRod* Rod_i : RodSystemArray)
	{
		check(Rod_i);

		Rod_i->ApplyPosCorrections2Bodies(
			Bodies
		);
	}
}

// -----------------------------------------------------------------------------
// Computation helpers
// -----------------------------------------------------------------------------

// Matrix A
// -----------------------------------------------------------------------------

void FRodSys::UpdateAMatrix(
	const TArray<FBody>& Bodies
)
{
	const int32 NumRods =
		RodSystemArray.Num();

	for (
		int32 Row = 0;
		Row < NumRods;
		++Row
		)
	{
		for (
			int32 Column = 0;
			Column < NumRods;
			++Column
			)
		{
			check(RodSystemArray[Row]);
			check(RodSystemArray[Column]);

			MatrixIndex2ArrayIndex(
				Row,
				Column
			) =
				ComputeA_ij(
					*RodSystemArray[Row],
					*RodSystemArray[Column],
					Bodies
				);
		}
	}
}

// A_ij = J_i M^-1 J_j^T

double FRodSys::ComputeA_ij(
	const FPendulumRod& Rod_i,
	const FPendulumRod& Rod_j,
	const TArray<FBody>& Bodies
) const
{
	int32 PivotIndex_i = INDEX_NONE;
	int32 BobIndex_i = INDEX_NONE;

	int32 PivotIndex_j = INDEX_NONE;
	int32 BobIndex_j = INDEX_NONE;

	Rod_i.GetConnectedBodies(
		PivotIndex_i,
		BobIndex_i
	);

	Rod_j.GetConnectedBodies(
		PivotIndex_j,
		BobIndex_j
	);

	const FRodJacobian& Jacobian_i =
		Rod_i.GetRodJacobian();

	const FRodJacobian& Jacobian_j =
		Rod_j.GetRodJacobian();

	const FRodExtreme Pivot_i
	{
		PivotIndex_i,
		Jacobian_i.JPivot
	};

	const FRodExtreme Bob_i
	{
		BobIndex_i,
		Jacobian_i.JBob
	};

	const FRodExtreme Pivot_j
	{
		PivotIndex_j,
		Jacobian_j.JPivot
	};

	const FRodExtreme Bob_j
	{
		BobIndex_j,
		Jacobian_j.JBob
	};

	const auto ComputeA_ijComponent =
		[&Bodies](
			const FRodExtreme& Rod_iExtreme,
			const FRodExtreme& Rod_jExtreme
			) -> double
		{
			if (
				Rod_iExtreme.BodyIndex
				!= Rod_jExtreme.BodyIndex
				)
			{
				return 0.0;
			}

			const int32 SharedBodyIndex = Rod_iExtreme.BodyIndex;

			check(Bodies.IsValidIndex(SharedBodyIndex));

			const FBody& SharedBody = Bodies[SharedBodyIndex];

			check(
				FMath::IsFinite(SharedBody.Mass)
				&& SharedBody.Mass > UE_SMALL_NUMBER
			);

			const double InverseMass =
				1.0 / SharedBody.Mass;

			double A_ijComponent = 0.0;

			if (!SharedBody.bXFixed)
			{
				A_ijComponent +=
					Rod_iExtreme.Jacobian.X
					* Rod_jExtreme.Jacobian.X
					* InverseMass;
			}

			if (!SharedBody.bYFixed)
			{
				A_ijComponent +=
					Rod_iExtreme.Jacobian.Y
					* Rod_jExtreme.Jacobian.Y
					* InverseMass;
			}

			return A_ijComponent;
		};

	/*
	 * A_ij = J_i M^-1 J_j^T
	 *
	 * Each rod contributes one Jacobian block for its pivot
	 * and another for its bob. Only blocks associated with
	 * the same body produce a non-zero component.
	 */

	return
		ComputeA_ijComponent(
			Pivot_i,
			Pivot_j
		)
		+
		ComputeA_ijComponent(
			Pivot_i,
			Bob_j
		)
		+
		ComputeA_ijComponent(
			Bob_i,
			Pivot_j
		)
		+
		ComputeA_ijComponent(
			Bob_i,
			Bob_j
		);
}

// -----------------------------------------------------------------------------
// Vector B: Forces, Velocity, Position
// -----------------------------------------------------------------------------

void FRodSys::UpdateForceBVector(
	const TArray<FBody>& Bodies
)
{
	const int32 NumRods =
		RodSystemArray.Num();

	for (
		int32 Row = 0;
		Row < NumRods;
		++Row
		)
	{
		check(RodSystemArray[Row]);

		ForceBVector[Row] =
			ComputeForceB_i(
				*RodSystemArray[Row],
				Bodies
			);
	}
}

double FRodSys::ComputeForceB_i(
	const FPendulumRod& Rod_i,
	const TArray<FBody>& Bodies
) const
{
	int32 PivotIndex_i = INDEX_NONE;
	int32 BobIndex_i = INDEX_NONE;

	Rod_i.GetConnectedBodies(
		PivotIndex_i,
		BobIndex_i
	);

	const FRodJacobian& Jacobian_i =
		Rod_i.GetRodJacobian();

	const FRodExtreme Pivot_i
	{
		PivotIndex_i,
		Jacobian_i.JPivot
	};

	const FRodExtreme Bob_i
	{
		BobIndex_i,
		Jacobian_i.JBob
	};

	const auto ComputeB_iComponent =
		[&Bodies](
			const FRodExtreme& Rod_iExtreme
			) -> double
		{
			check(Bodies.IsValidIndex(Rod_iExtreme.BodyIndex));

			const FBody& Body = Bodies[Rod_iExtreme.BodyIndex];

			check(
				FMath::IsFinite(Body.Mass)
				&& Body.Mass > UE_SMALL_NUMBER
			);

			const double InverseMass = 1.0 / Body.Mass;

			double B_iComponent = 0.0;

			if (!Body.bXFixed)
			{
				B_iComponent +=
					Rod_iExtreme.Jacobian.X
					* Body.NetForce.X
					* InverseMass;
			}

			if (!Body.bYFixed)
			{
				B_iComponent +=
					Rod_iExtreme.Jacobian.Y
					* Body.NetForce.Y
					* InverseMass;
			}

			return B_iComponent;
		};

	const double JMinvF_i =
		ComputeB_iComponent(Pivot_i)
		+
		ComputeB_iComponent(Bob_i);

	const double JDotV_i = Rod_i.GetJDotV();

	/*
	 * Acceleration-level constraint equation:
	 *
	 * J_i a + JDot_i v = 0
	 *
	 * Substituting:
	 *
	 * a = M^-1 (F_ext + J^T Lambda)
	 *
	 * gives:
	 *
	 * A Lambda = B
	 *
	 * where:
	 *
	 * B_i = -(J_i M^-1 F_ext + JDot_i v)
	 */
	return -(
		JMinvF_i
		+ JDotV_i
		);
}

void FRodSys::UpdateVelocityBVector()
{
	const int32 NumRods =
		RodSystemArray.Num();

	check(
		VelocityBVector.Num()
		== NumRods
	);

	for (
		int32 Rod_iIndex = 0;
		Rod_iIndex < NumRods;
		++Rod_iIndex
		)
	{
		const FPendulumRod* Rod_i =
			RodSystemArray[Rod_iIndex];

		check(Rod_i);

		VelocityBVector[Rod_iIndex] =
			-Rod_i->GetVelocityConstraintError();
	}
}

void FRodSys::UpdatePositionBVector()
{
	const int32 NumRods =
		RodSystemArray.Num();

	check(
		PositionBVector.Num()
		== NumRods
	);

	for (
		int32 Rod_iIndex = 0;
		Rod_iIndex < NumRods;
		++Rod_iIndex
		)
	{
		const FPendulumRod* Rod_i =
			RodSystemArray[Rod_iIndex];

		check(Rod_i);

		PositionBVector[Rod_iIndex] =
			-Rod_i->GetConstraintFunctionValue();
	}
}

// -----------------------------------------------------------------------------
// Error function
// -----------------------------------------------------------------------------

double FRodSys::ComputeMaxPositionConstraintError() const
{
	double MaxError = 0.0;

	for (const FPendulumRod* Rod_i : RodSystemArray)
	{
		check(Rod_i);

		const double Error_i =
			FMath::Abs(
				Rod_i->GetConstraintFunctionValue()
			);

		MaxError =
			FMath::Max(
				MaxError,
				Error_i
			);
	}

	return MaxError;
}

// -----------------------------------------------------------------------------
// Matrix Management
// -----------------------------------------------------------------------------

double& FRodSys::MatrixIndex2ArrayIndex(
	int32 Row,
	int32 Column
)
{
	const int32 NumRods =
		RodSystemArray.Num();

	check(Row >= 0 && Row < NumRods);
	check(Column >= 0 && Column < NumRods);

	return ARodSysMatrix[
		Row * NumRods + Column
	];
}

const double& FRodSys::MatrixIndex2ArrayIndex(
	int32 Row,
	int32 Column
) const
{
	const int32 NumRods =
		RodSystemArray.Num();

	check(Row >= 0 && Row < NumRods);
	check(Column >= 0 && Column < NumRods);

	return ARodSysMatrix[
		Row * NumRods + Column
	];
}

