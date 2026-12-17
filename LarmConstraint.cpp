// Copyright LARM. All Rights Reserved.

#include "Physics/LarmConstraint.h"
#include "Physics/LarmConstraintSettings.h"
#include "Components/PrimitiveComponent.h"
#include "PhysicsEngine/BodyInstance.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "PBDRigidsSolver.h"
#include "Chaos/PBDJointConstraintData.h"
#include "Chaos/ParticleHandle.h"
#include "Chaos/PhysicsObjectInternalInterface.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"
#include "Curves/RichCurve.h"

#if WITH_EDITOR
#include "UObject/UnrealType.h"
#include "Engine/BlueprintGeneratedClass.h"
#include "Engine/SimpleConstructionScript.h"
#include "Engine/SCS_Node.h"
#include "PrimitiveSceneProxy.h"
#include "SceneManagement.h"

namespace LarmDebugDraw
{
	static void DrawArc(FPrimitiveDrawInterface* PDI, const FVector& Center, const FVector& AxisU, const FVector& AxisV, float Radius, float HalfAngleDeg, bool bFree, const FLinearColor& Color, float Thickness, int32 Segments = 24)
	{
		const float StartRad = bFree ? -PI : -FMath::DegreesToRadians(HalfAngleDeg);
		const float EndRad = bFree ? PI : FMath::DegreesToRadians(HalfAngleDeg);
		FVector Prev = Center + (AxisU * FMath::Cos(StartRad) + AxisV * FMath::Sin(StartRad)) * Radius;
		for (int32 i = 1; i <= Segments; ++i)
		{
			const float T = static_cast<float>(i) / static_cast<float>(Segments);
			const float Angle = FMath::Lerp(StartRad, EndRad, T);
			const FVector Curr = Center + (AxisU * FMath::Cos(Angle) + AxisV * FMath::Sin(Angle)) * Radius;
			PDI->DrawLine(Prev, Curr, Color, SDPG_Foreground, Thickness);
			Prev = Curr;
		}
		if (!bFree)
		{
			PDI->DrawLine(Center, Center + (AxisU * FMath::Cos(StartRad) + AxisV * FMath::Sin(StartRad)) * Radius, Color, SDPG_Foreground, Thickness * 0.85f);
			PDI->DrawLine(Center, Center + (AxisU * FMath::Cos(EndRad) + AxisV * FMath::Sin(EndRad)) * Radius, Color, SDPG_Foreground, Thickness * 0.85f);
		}
	}

	static void DrawDiamond(FPrimitiveDrawInterface* PDI, const FVector& C, float R, const FLinearColor& Color, float Thickness)
	{
		const FVector PX = C + FVector(R, 0, 0), NX = C - FVector(R, 0, 0);
		const FVector PY = C + FVector(0, R, 0), NY = C - FVector(0, R, 0);
		const FVector PZ = C + FVector(0, 0, R), NZ = C - FVector(0, 0, R);
		PDI->DrawLine(PX, PY, Color, SDPG_Foreground, Thickness);
		PDI->DrawLine(PY, NX, Color, SDPG_Foreground, Thickness);
		PDI->DrawLine(NX, NY, Color, SDPG_Foreground, Thickness);
		PDI->DrawLine(NY, PX, Color, SDPG_Foreground, Thickness);
		PDI->DrawLine(PZ, PX, Color, SDPG_Foreground, Thickness);
		PDI->DrawLine(PZ, NX, Color, SDPG_Foreground, Thickness);
		PDI->DrawLine(PZ, PY, Color, SDPG_Foreground, Thickness);
		PDI->DrawLine(PZ, NY, Color, SDPG_Foreground, Thickness);
		PDI->DrawLine(NZ, PX, Color, SDPG_Foreground, Thickness);
		PDI->DrawLine(NZ, NX, Color, SDPG_Foreground, Thickness);
		PDI->DrawLine(NZ, PY, Color, SDPG_Foreground, Thickness);
		PDI->DrawLine(NZ, NY, Color, SDPG_Foreground, Thickness);
	}
}

class FLarmConstraintDebugSceneProxy final : public FPrimitiveSceneProxy
{
public:
	FLarmConstraintDebugSceneProxy(const ULarmConstraintDebugProxyComp* InComponent, const ULarmConstraint* InConstraint)
		: FPrimitiveSceneProxy(InComponent)
		, ConstraintRef(InConstraint)
	{
		bWillEverBeLit = false;
	}

	virtual SIZE_T GetTypeHash() const override
	{
		static size_t UniquePointer;
		return reinterpret_cast<size_t>(&UniquePointer);
	}

	virtual void GetDynamicMeshElements(const TArray<const FSceneView*>& Views, const FSceneViewFamily& ViewFamily, uint32 VisibilityMap, FMeshElementCollector& Collector) const override
	{
		const ULarmConstraint* C = ConstraintRef.Get();
		if (!C || !C->bShowVisualizer || !C->bAlwaysShowInEditor)
		{
			return;
		}

		const FTransform WorldTM = C->GetComponentTransform();
		const FVector Origin = WorldTM.GetLocation();
		const FVector AxisX = WorldTM.GetUnitAxis(EAxis::X);
		const FVector AxisY = WorldTM.GetUnitAxis(EAxis::Y);
		const FVector AxisZ = WorldTM.GetUnitAxis(EAxis::Z);
		const float Size = FMath::Max(C->VisualizerSize, 5.0f);
		const float Thick = FMath::Max(C->LineThickness, 1.0f);
		const FLarmConstraintSettingsData& S = C->Settings;

		for (int32 ViewIndex = 0; ViewIndex < Views.Num(); ++ViewIndex)
		{
			if (!(VisibilityMap & (1 << ViewIndex)))
			{
				continue;
			}
			FPrimitiveDrawInterface* PDI = Collector.GetPDI(ViewIndex);
			const float PivotR = FMath::Max(Size * 0.1f, 3.0f);
			PDI->DrawLine(Origin - AxisX * PivotR, Origin + AxisX * PivotR, FLinearColor::White, SDPG_Foreground, Thick);
			PDI->DrawLine(Origin - AxisY * PivotR, Origin + AxisY * PivotR, FLinearColor::White, SDPG_Foreground, Thick);
			PDI->DrawLine(Origin - AxisZ * PivotR, Origin + AxisZ * PivotR, FLinearColor::White, SDPG_Foreground, Thick);

			auto DrawLinear = [&](const FVector& Axis, const FLarmLinearAxisSettings& AS, const FLinearColor& Col)
			{
				if (AS.bLocked) return;
				if (AS.bLimited && AS.Limit > KINDA_SMALL_NUMBER)
				{
					const float L = AS.Limit;
					PDI->DrawLine(Origin - Axis * L, Origin + Axis * L, Col, SDPG_Foreground, Thick);
					const FVector Cap = (FMath::Abs(FVector::DotProduct(Axis, AxisZ)) > 0.9f) ? AxisX : AxisZ;
					const float CapLen = Size * 0.18f;
					PDI->DrawLine(Origin + Axis * L - Cap * CapLen, Origin + Axis * L + Cap * CapLen, Col, SDPG_Foreground, Thick);
					PDI->DrawLine(Origin - Axis * L - Cap * CapLen, Origin - Axis * L + Cap * CapLen, Col, SDPG_Foreground, Thick);
				}
				else
				{
					PDI->DrawLine(Origin - Axis * Size * 1.4f, Origin + Axis * Size * 1.4f, Col * 0.85f, SDPG_Foreground, Thick * 0.8f);
				}
			};
			DrawLinear(AxisX, S.LinearX, FLinearColor(1.0f, 0.2f, 0.2f));
			DrawLinear(AxisY, S.LinearY, FLinearColor(0.2f, 1.0f, 0.2f));
			DrawLinear(AxisZ, S.LinearZ, FLinearColor(0.25f, 0.55f, 1.0f));

			if ((!S.LinearX.bLocked && S.LinearX.bEnablePositionDrive) || (!S.LinearY.bLocked && S.LinearY.bEnablePositionDrive) || (!S.LinearZ.bLocked && S.LinearZ.bEnablePositionDrive))
			{
				const FVector TargetW = WorldTM.TransformPositionNoScale(S.LinearPositionTarget);
				const FLinearColor TCol(0.4f, 1.0f, 0.15f);
				PDI->DrawLine(Origin, TargetW, TCol, SDPG_Foreground, Thick * 0.7f);
				LarmDebugDraw::DrawDiamond(PDI, TargetW, FMath::Max(Size * 0.14f, 4.0f), TCol, Thick * 0.9f);
			}

			const FTransform OffTM = FTransform(S.AngularLimitOffset.Quaternion()) * WorldTM;
			const FVector OffX = OffTM.GetUnitAxis(EAxis::X);
			const FVector OffY = OffTM.GetUnitAxis(EAxis::Y);
			const FVector OffZ = OffTM.GetUnitAxis(EAxis::Z);
			if (!S.Twist.bLocked) LarmDebugDraw::DrawArc(PDI, Origin, OffY, OffZ, Size * 0.85f, S.Twist.LimitDegrees, S.Twist.bFree, FLinearColor(1.0f, 0.85f, 0.1f), Thick);
			if (!S.Swing1.bLocked) LarmDebugDraw::DrawArc(PDI, Origin, OffX, OffY, Size, S.Swing1.LimitDegrees, S.Swing1.bFree, FLinearColor(0.1f, 0.95f, 0.95f), Thick);
			if (!S.Swing2.bLocked) LarmDebugDraw::DrawArc(PDI, Origin, OffX, OffZ, Size * 1.05f, S.Swing2.LimitDegrees, S.Swing2.bFree, FLinearColor(1.0f, 0.25f, 0.85f), Thick);

			if ((!S.Twist.bLocked && S.Twist.bEnablePositionDrive) || (!S.Swing1.bLocked && S.Swing1.bEnablePositionDrive) || (!S.Swing2.bLocked && S.Swing2.bEnablePositionDrive))
			{
				const FVector Dir = (WorldTM.GetRotation() * S.AngularOrientationTarget.Quaternion()).RotateVector(FVector::ForwardVector);
				const FVector End = Origin + Dir * Size * 1.2f;
				PDI->DrawLine(Origin, End, FLinearColor(1.0f, 0.95f, 0.2f), SDPG_Foreground, Thick);
				LarmDebugDraw::DrawDiamond(PDI, End, FMath::Max(Size * 0.08f, 2.5f), FLinearColor(1.0f, 0.95f, 0.2f), Thick * 0.8f);
			}
		}
	}

	virtual FPrimitiveViewRelevance GetViewRelevance(const FSceneView* View) const override
	{
		FPrimitiveViewRelevance Result;
		Result.bDrawRelevance = IsShown(View) && !View->Family->EngineShowFlags.Game;
		Result.bDynamicRelevance = true;
		Result.bShadowRelevance = false;
		Result.bEditorPrimitiveRelevance = true;
		return Result;
	}

	virtual uint32 GetMemoryFootprint() const override { return sizeof(*this) + GetAllocatedSize(); }

private:
	TWeakObjectPtr<const ULarmConstraint> ConstraintRef;
};
#endif

ULarmConstraintDebugProxyComp::ULarmConstraintDebugProxyComp()
{
	PrimaryComponentTick.bCanEverTick = false;
	SetHiddenInGame(true);
	SetCollisionEnabled(ECollisionEnabled::NoCollision);
	SetGenerateOverlapEvents(false);
	SetCastShadow(false);
	bIsEditorOnly = true;
	bSelectable = false;
}

#if WITH_EDITOR
FPrimitiveSceneProxy* ULarmConstraintDebugProxyComp::CreateSceneProxy()
{
	const ULarmConstraint* OuterConstraint = OwnerConstraint.Get();
	return OuterConstraint ? new FLarmConstraintDebugSceneProxy(this, OuterConstraint) : nullptr;
}

FBoxSphereBounds ULarmConstraintDebugProxyComp::CalcBounds(const FTransform& LocalToWorld) const
{
	float Extent = 120.0f;
	if (const ULarmConstraint* C = OwnerConstraint.Get())
	{
		Extent = FMath::Max3(C->VisualizerSize * 1.6f, C->Settings.GetMaxLinearLimit() + 20.0f, static_cast<float>(C->Settings.LinearPositionTarget.Size()) + 20.0f);
	}
	return FBoxSphereBounds(LocalToWorld.GetLocation(), FVector(Extent), Extent);
}
#endif

namespace LarmConstraintHelpers
{
	static void ClampCurveKeys01(FRuntimeFloatCurve& Curve)
	{
		FRichCurve* RC = Curve.GetRichCurve();
		if (!RC)
		{
			return;
		}
		TArray<FKeyHandle> KeysToUpdate;
		for (auto It = RC->GetKeyHandleIterator(); It; ++It)
		{
			const float Time = RC->GetKeyTime(*It);
			if (Time < 0.0f || Time > 1.0f)
			{
				KeysToUpdate.Add(*It);
			}
		}
		for (FKeyHandle Handle : KeysToUpdate)
		{
			const float Clamped = FMath::Clamp(RC->GetKeyTime(Handle), 0.0f, 1.0f);
			RC->SetKeyTime(Handle, Clamped);
		}
	}

	static void SyncAxisMotionCheckboxes(bool& bFree, bool& bLocked, bool& bLimited, FName ChangedProp)
	{
		if (ChangedProp == TEXT("bFree") && bFree)
		{
			bLocked = false;
			bLimited = false;
		}
		else if (ChangedProp == TEXT("bLocked") && bLocked)
		{
			bFree = false;
			bLimited = false;
		}
		else if (ChangedProp == TEXT("bLimited") && bLimited)
		{
			bFree = false;
			bLocked = false;
		}
		else if (!bFree && !bLocked && !bLimited)
		{
			// Always keep one checked (default back to Locked)
			bLocked = true;
		}
	}

	static constexpr float StiffnessScale = 1000.0f;
	static constexpr float AngularStiffnessScale = 1000000.0f;

	static double ComputeEffectiveMass(double MassA, double MassB, bool bAIsDynamic, bool bAccelMode)
	{
		if (bAccelMode)
		{
			return 1.0;
		}
		const double SafeB = (MassB > KINDA_SMALL_NUMBER) ? MassB : 1.0;
		if (!bAIsDynamic || MassA <= KINDA_SMALL_NUMBER)
		{
			return SafeB;
		}
		return (MassA * SafeB) / (MassA + SafeB);
	}

	static double ZetaToDamping(double Zeta, double EffectiveK, double EffectiveMass)
	{
		if (EffectiveK <= 0.0 || EffectiveMass <= 0.0)
		{
			return Zeta * 2.0 * FMath::Sqrt(FMath::Max(EffectiveMass, 1.0));
		}
		return Zeta * 2.0 * FMath::Sqrt(EffectiveK * EffectiveMass);
	}

	static double GetBodyMassSafe(const UPrimitiveComponent* Comp, FName BoneName, bool& bOutIsDynamic)
	{
		bOutIsDynamic = false;
		if (!Comp)
		{
			return 0.0;
		}
		if (const FBodyInstance* BI = Comp->GetBodyInstance(BoneName))
		{
			bOutIsDynamic = BI->bSimulatePhysics;
			if (bOutIsDynamic)
			{
				const double M = BI->GetBodyMass();
				return (M > KINDA_SMALL_NUMBER) ? M : 1.0;
			}
		}
		return 0.0;
	}

	static double GetBodyInertiaSafe(const UPrimitiveComponent* Comp, FName BoneName, int32 Axis, bool& bOutIsDynamic)
	{
		bOutIsDynamic = false;
		if (!Comp)
		{
			return 0.0;
		}
		if (const FBodyInstance* BI = Comp->GetBodyInstance(BoneName))
		{
			bOutIsDynamic = BI->bSimulatePhysics;
			if (bOutIsDynamic)
			{
				const FVector I = BI->GetBodyInertiaTensor();
				const double Val = (Axis == 0) ? I.X : ((Axis == 1) ? I.Y : I.Z);
				return (Val > KINDA_SMALL_NUMBER) ? Val : 1.0;
			}
		}
		return 0.0;
	}

	static FLarmCurveLUT BakeCurve(const FRuntimeFloatCurve& Curve, bool bEnable)
	{
		FLarmCurveLUT LUT;
		const FRichCurve* RichCurve = Curve.GetRichCurveConst();
		if (!bEnable || !RichCurve || RichCurve->GetNumKeys() == 0)
		{
			LUT.bActive = false;
			return LUT;
		}
		LUT.bActive = true;
		for (int32 i = 0; i < FLarmCurveLUT::NumSamples; ++i)
		{
			const float T = static_cast<float>(i) / static_cast<float>(FLarmCurveLUT::NumSamples - 1);
			LUT.Samples[i] = RichCurve->Eval(T, 1.0f);
		}
		return LUT;
	}

	static Chaos::FReal GetAxisComponent(const FVector& V, int32 Axis)
	{
		return (Axis == 0) ? V.X : ((Axis == 1) ? V.Y : V.Z);
	}

	static void SetAxisComponent(FVector& V, int32 Axis, double Val)
	{
		if (Axis == 0) V.X = Val;
		else if (Axis == 1) V.Y = Val;
		else V.Z = Val;
	}

	static Chaos::FPBDRigidParticleHandle* FindParticleByUniqueIdx(Chaos::FPBDRigidsSolver* Solver, const Chaos::FUniqueIdx& Idx)
	{
		if (!Solver || !Idx.IsValid())
		{
			return nullptr;
		}
		auto& Particles = Solver->GetParticles();
		auto& Dynamics = Particles.GetNonDisabledDynamicView();
		for (auto& Particle : Dynamics)
		{
			if (Particle.UniqueIdx() == Idx)
			{
				return Particle.Handle()->CastToRigidParticle();
			}
		}
		return nullptr;
	}
}

void FLarmConstraintSimCallback::OnPreSimulate_Internal()
{
	if (const FLarmConstraintSimInput* NewInput = GetConsumerInput_Internal())
	{
		CachedInput = *NewInput;
	}

	if (!CachedInput.bValid)
	{
		return;
	}

	Chaos::FPBDRigidsSolver* RigidsSolver = static_cast<Chaos::FPBDRigidsSolver*>(GetSolver());
	if (!RigidsSolver)
	{
		return;
	}

	Chaos::FPBDRigidParticleHandle* ParticleB = LarmConstraintHelpers::FindParticleByUniqueIdx(RigidsSolver, CachedInput.BodyBIdx);
	if (!ParticleB || ParticleB->InvM() <= 0.0)
	{
		return;
	}

	Chaos::FPBDRigidParticleHandle* ParticleA = LarmConstraintHelpers::FindParticleByUniqueIdx(RigidsSolver, CachedInput.BodyAIdx);

	const FVector PosA = ParticleA ? ParticleA->GetX() : FVector::ZeroVector;
	const FQuat RotA = ParticleA ? ParticleA->GetR() : FQuat::Identity;
	const FVector VelA = ParticleA ? ParticleA->GetV() : FVector::ZeroVector;
	const FVector AngVelA = ParticleA ? ParticleA->GetW() : FVector::ZeroVector;

	const FVector PosB = ParticleB->GetX();
	const FQuat RotB = ParticleB->GetR();
	const FVector VelB = ParticleB->GetV();
	const FVector AngVelB = ParticleB->GetW();

	const FTransform FrameAWorld = CachedInput.LocalFrameA * FTransform(RotA, PosA);
	const FTransform FrameBWorld = CachedInput.LocalFrameB * FTransform(RotB, PosB);

	const FVector AnchorA = FrameAWorld.GetLocation();
	const FVector AnchorB = FrameBWorld.GetLocation();
	const FQuat JointRotA = FrameAWorld.GetRotation();
	const FQuat JointRotB = FrameBWorld.GetRotation();

	// Velocity of each anchor point including rotational arm contribution
	const FVector VelAnchorA = VelA + FVector::CrossProduct(AngVelA, AnchorA - PosA);
	const FVector VelAnchorB = VelB + FVector::CrossProduct(AngVelB, AnchorB - PosB);

	const FVector RelPosLocal = JointRotA.UnrotateVector(AnchorB - AnchorA);
	const FVector RelVelLocal = JointRotA.UnrotateVector(VelAnchorB - VelAnchorA);

	const double MassB = (ParticleB->M() > 0.0) ? ParticleB->M() : 1.0;

	// --- Linear Delta Forces (curves + asymmetric compression/rebound) ---
	FVector DeltaForceLocal = FVector::ZeroVector;
	for (int32 i = 0; i < 3; ++i)
	{
		const FLarmAxisCallbackData& Axis = CachedInput.LinearAxes[i];
		if (!Axis.bActive)
		{
			continue;
		}

		const double Error = LarmConstraintHelpers::GetAxisComponent(CachedInput.LinearTargetPos, i) - LarmConstraintHelpers::GetAxisComponent(RelPosLocal, i);
		const double VelRel = LarmConstraintHelpers::GetAxisComponent(RelVelLocal, i);
		const double VelTarget = LarmConstraintHelpers::GetAxisComponent(CachedInput.LinearTargetVel, i);
		const double VelErr = VelTarget - VelRel;

		const double NormX = (Axis.bLimited && Axis.Limit > KINDA_SMALL_NUMBER)
			? FMath::Clamp(FMath::Abs(LarmConstraintHelpers::GetAxisComponent(RelPosLocal, i)) / Axis.Limit, 0.0, 1.0)
			: 0.0;

		const double KMult = Axis.StiffnessLUT.Eval(static_cast<float>(NormX));
		const double CMult = Axis.DampingLUT.Eval(static_cast<float>(NormX));

		// Compressing = moving away from target (Error and VelRel have opposite signs -> distance growing)
		const bool bCompressing = (FMath::Abs(LarmConstraintHelpers::GetAxisComponent(RelPosLocal, i)) > KINDA_SMALL_NUMBER)
			? ((LarmConstraintHelpers::GetAxisComponent(RelPosLocal, i) * VelRel) > 0.0)
			: false;
		const double EffectiveC = (bCompressing ? Axis.CompressionC : Axis.ReboundC) * CMult;

		double DeltaF = 0.0;
		const double PosCur = LarmConstraintHelpers::GetAxisComponent(RelPosLocal, i);
		if (Axis.bEnablePos)
		{
			DeltaF += (KMult - 1.0) * Axis.BaseK * Error;
		}
		if (Axis.bEnableVel || Axis.bEnablePos)
		{
			DeltaF += (EffectiveC - Axis.BaseC) * VelErr;
		}

		// Independent per-axis linear limit soft-wall (when X, Y, Z limits differ!)
		if (Axis.bEnforcePerAxisLimit && FMath::Abs(PosCur) > Axis.Limit)
		{
			const double Sign = (PosCur >= 0.0) ? 1.0 : -1.0;
			const double Penetration = FMath::Abs(PosCur) - Axis.Limit;
			const double OutwardVel = VelRel * Sign;
			const double WallF = -(Axis.SoftLimitK * Penetration + Axis.SoftLimitC * FMath::Max(OutwardVel, 0.0)) * Sign;
			DeltaF += WallF;
		}

		if (CachedInput.bLinearAccelMode)
		{
			DeltaF *= MassB;
		}

		if (Axis.MaxForce > 0.0f)
		{
			DeltaF = FMath::Clamp(DeltaF, -static_cast<double>(Axis.MaxForce), static_cast<double>(Axis.MaxForce));
		}

		LarmConstraintHelpers::SetAxisComponent(DeltaForceLocal, i, DeltaF);
	}

	if (!DeltaForceLocal.IsNearlyZero(1e-3))
	{
		const FVector DeltaForceWorld = JointRotA.RotateVector(DeltaForceLocal);
		ParticleB->AddForce(DeltaForceWorld);
		if (ParticleA && ParticleA->InvM() > 0.0)
		{
			ParticleA->AddForce(-DeltaForceWorld);
		}
	}

	// --- Angular Delta Torques (curves + asymmetric compression/rebound) ---
	const FQuat RelRot = (JointRotA.Inverse() * JointRotB).GetNormalized();
	FVector RelAxis;
	double RelAngleRad = 0.0;
	RelRot.ToAxisAndAngle(RelAxis, RelAngleRad);
	if (RelAngleRad > PI)
	{
		RelAngleRad -= TWO_PI;
	}
	const FVector RelAngleVec = RelAxis * RelAngleRad;
	const FVector RelAngVelLocal = JointRotA.UnrotateVector(AngVelB - AngVelA);

	FVector TargetAxis;
	double TargetAngleRad = 0.0;
	CachedInput.AngularTargetRot.ToAxisAndAngle(TargetAxis, TargetAngleRad);
	if (TargetAngleRad > PI)
	{
		TargetAngleRad -= TWO_PI;
	}
	const FVector TargetAngleVec = TargetAxis * TargetAngleRad;

	FVector DeltaTorqueLocal = FVector::ZeroVector;
	for (int32 i = 0; i < 3; ++i)
	{
		const FLarmAxisCallbackData& Axis = CachedInput.AngularAxes[i];
		if (!Axis.bActive)
		{
			continue;
		}

		const double AngleCur = LarmConstraintHelpers::GetAxisComponent(RelAngleVec, i);
		const double AngleTarget = LarmConstraintHelpers::GetAxisComponent(TargetAngleVec, i);
		const double AngleErr = AngleTarget - AngleCur;
		const double AngVelRel = LarmConstraintHelpers::GetAxisComponent(RelAngVelLocal, i);
		const double AngVelErr = LarmConstraintHelpers::GetAxisComponent(CachedInput.AngularTargetVel, i) - AngVelRel;

		const double NormX = (Axis.bLimited && Axis.Limit > KINDA_SMALL_NUMBER)
			? FMath::Clamp(FMath::Abs(AngleCur) / Axis.Limit, 0.0, 1.0)
			: 0.0;

		const double KMult = Axis.StiffnessLUT.Eval(static_cast<float>(NormX));
		const double CMult = Axis.DampingLUT.Eval(static_cast<float>(NormX));
		const bool bCompressing = (AngleCur * AngVelRel) > 0.0;
		const double EffectiveC = (bCompressing ? Axis.CompressionC : Axis.ReboundC) * CMult;

		double DeltaT = 0.0;
		if (Axis.bEnablePos)
		{
			DeltaT += (KMult - 1.0) * Axis.BaseK * AngleErr;
		}
		if (Axis.bEnableVel || Axis.bEnablePos)
		{
			DeltaT += (EffectiveC - Axis.BaseC) * AngVelErr;
		}

		if (CachedInput.bAngularAccelMode)
		{
			const FVector InvI(ParticleB->InvI());
			const double InvIAxis = FMath::Max(LarmConstraintHelpers::GetAxisComponent(InvI, i), 1e-6);
			DeltaT /= InvIAxis;
		}

		if (Axis.MaxForce > 0.0f)
		{
			DeltaT = FMath::Clamp(DeltaT, -static_cast<double>(Axis.MaxForce), static_cast<double>(Axis.MaxForce));
		}

		LarmConstraintHelpers::SetAxisComponent(DeltaTorqueLocal, i, DeltaT);
	}

	if (!DeltaTorqueLocal.IsNearlyZero(1e-3))
	{
		const FVector DeltaTorqueWorld = JointRotA.RotateVector(DeltaTorqueLocal);
		ParticleB->AddTorque(DeltaTorqueWorld);
		if (ParticleA && ParticleA->InvM() > 0.0)
		{
			ParticleA->AddTorque(-DeltaTorqueWorld);
		}
	}
}

ULarmConstraint::ULarmConstraint()
{
	PrimaryComponentTick.bCanEverTick = false;
	bWantsInitializeComponent = true;
}

TArray<FName> ULarmConstraint::GetAvailableProfileNames() const
{
	return ULarmConstraintSettings::GetAllProfileNames();
}

TArray<FName> ULarmConstraint::GetOwnerPrimitiveComponentNames() const
{
	TArray<FName> Names;
	Names.Add(NAME_None);

	if (const AActor* Owner = GetOwner())
	{
		TArray<UPrimitiveComponent*> Prims;
		Owner->GetComponents<UPrimitiveComponent>(Prims);
		for (const UPrimitiveComponent* Prim : Prims)
		{
			if (Prim)
			{
				Names.AddUnique(Prim->GetFName());
			}
		}
	}

#if WITH_EDITOR
	// Inside the Blueprint Editor SCS, GetOwner() is null — inspect the Blueprint's SCS nodes directly!
	if (Names.Num() <= 1)
	{
		const UObject* OuterObj = GetOuter();
		while (OuterObj)
		{
			if (const UBlueprintGeneratedClass* BPGC = Cast<UBlueprintGeneratedClass>(OuterObj))
			{
				if (const USimpleConstructionScript* SCS = BPGC->SimpleConstructionScript)
				{
					for (const USCS_Node* Node : SCS->GetAllNodes())
					{
						if (Node && Node->ComponentClass && Node->ComponentClass->IsChildOf(UPrimitiveComponent::StaticClass()))
						{
							Names.AddUnique(Node->GetVariableName());
						}
					}
				}
				break;
			}
			OuterObj = OuterObj->GetOuter();
		}
	}
#endif

	return Names;
}

void ULarmConstraint::InitializeComponent()
{
	Super::InitializeComponent();

	// Capture hierarchy BEFORE UE5 detaches physics-simulating components at BeginPlay!
	if (USceneComponent* Parent = GetAttachParent())
	{
		CachedParentBody = Cast<UPrimitiveComponent>(Parent);
		if (USceneComponent* Grandparent = Parent->GetAttachParent())
		{
			CachedGrandparentBody = Cast<UPrimitiveComponent>(Grandparent);
		}
	}
}

void ULarmConstraint::BeginPlay()
{
	Super::BeginPlay();
	InitConstraint();
}

void ULarmConstraint::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	TermConstraint();
	Super::EndPlay(EndPlayReason);
}

void ULarmConstraint::OnRegister()
{
	Super::OnRegister();

#if WITH_EDITOR
	if (!AlwaysVisibleDebugComp && GetWorld() && !GetWorld()->IsGameWorld())
	{
		ULarmConstraintDebugProxyComp* Proxy = NewObject<ULarmConstraintDebugProxyComp>(this, NAME_None, RF_Transient | RF_TextExportTransient);
		if (Proxy)
		{
			Proxy->OwnerConstraint = this;
			Proxy->bIsEditorOnly = true;
			Proxy->SetupAttachment(this);
			Proxy->RegisterComponent();
			AlwaysVisibleDebugComp = Proxy;
		}
	}
#endif
}

void ULarmConstraint::OnUnregister()
{
#if WITH_EDITOR
	if (AlwaysVisibleDebugComp)
	{
		AlwaysVisibleDebugComp->DestroyComponent();
		AlwaysVisibleDebugComp = nullptr;
	}
#endif
	TermConstraint();
	Super::OnUnregister();
}

#if WITH_EDITOR
void ULarmConstraint::PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent)
{
	Super::PostEditChangeProperty(PropertyChangedEvent);

	if (!PropertyChangedEvent.Property)
	{
		return;
	}

	const FName PropName = PropertyChangedEvent.Property->GetFName();
	if (PropName == GET_MEMBER_NAME_CHECKED(ULarmConstraint, ProfileName))
	{
		FLarmConstraintSettingsData ProfileData;
		if (ULarmConstraintSettings::GetProfileSettings(ProfileName, ProfileData))
		{
			Settings = ProfileData;
		}
	}

#if WITH_EDITOR
	if (AlwaysVisibleDebugComp)
	{
		AlwaysVisibleDebugComp->UpdateBounds();
		AlwaysVisibleDebugComp->MarkRenderStateDirty();
	}
#endif
	if (bIsInitialized)
	{
		PushSettingsToChaos();
		UpdateCustomCallbackRegistration();
	}
}

void ULarmConstraint::PostEditChangeChainProperty(FPropertyChangedChainEvent& PropertyChangedEvent)
{
	Super::PostEditChangeChainProperty(PropertyChangedEvent);

	// Enforce mutually-exclusive radio checkboxes for Motion (Free / Locked / Limited)
	const FName LeafName = PropertyChangedEvent.Property ? PropertyChangedEvent.Property->GetFName() : NAME_None;
	if (LeafName == TEXT("bFree") || LeafName == TEXT("bLocked") || LeafName == TEXT("bLimited"))
	{
		FEditPropertyChain::TDoubleLinkedListNode* Node = PropertyChangedEvent.PropertyChain.GetHead();
		while (Node)
		{
			const FName N = Node->GetValue()->GetFName();
			if (N == TEXT("LinearX")) { LarmConstraintHelpers::SyncAxisMotionCheckboxes(Settings.LinearX.bFree, Settings.LinearX.bLocked, Settings.LinearX.bLimited, LeafName); break; }
			if (N == TEXT("LinearY")) { LarmConstraintHelpers::SyncAxisMotionCheckboxes(Settings.LinearY.bFree, Settings.LinearY.bLocked, Settings.LinearY.bLimited, LeafName); break; }
			if (N == TEXT("LinearZ")) { LarmConstraintHelpers::SyncAxisMotionCheckboxes(Settings.LinearZ.bFree, Settings.LinearZ.bLocked, Settings.LinearZ.bLimited, LeafName); break; }
			if (N == TEXT("Twist"))   { LarmConstraintHelpers::SyncAxisMotionCheckboxes(Settings.Twist.bFree, Settings.Twist.bLocked, Settings.Twist.bLimited, LeafName); break; }
			if (N == TEXT("Swing1"))  { LarmConstraintHelpers::SyncAxisMotionCheckboxes(Settings.Swing1.bFree, Settings.Swing1.bLocked, Settings.Swing1.bLimited, LeafName); break; }
			if (N == TEXT("Swing2"))  { LarmConstraintHelpers::SyncAxisMotionCheckboxes(Settings.Swing2.bFree, Settings.Swing2.bLocked, Settings.Swing2.bLimited, LeafName); break; }
			Node = Node->GetNextNode();
		}
	}

	// Keep all inline curve keys strictly inside X = [0.0, 1.0]
	LarmConstraintHelpers::ClampCurveKeys01(Settings.LinearX.StiffnessCurve);
	LarmConstraintHelpers::ClampCurveKeys01(Settings.LinearX.DampingCurve);
	LarmConstraintHelpers::ClampCurveKeys01(Settings.LinearY.StiffnessCurve);
	LarmConstraintHelpers::ClampCurveKeys01(Settings.LinearY.DampingCurve);
	LarmConstraintHelpers::ClampCurveKeys01(Settings.LinearZ.StiffnessCurve);
	LarmConstraintHelpers::ClampCurveKeys01(Settings.LinearZ.DampingCurve);
	LarmConstraintHelpers::ClampCurveKeys01(Settings.Twist.StiffnessCurve);
	LarmConstraintHelpers::ClampCurveKeys01(Settings.Twist.DampingCurve);
	LarmConstraintHelpers::ClampCurveKeys01(Settings.Swing1.StiffnessCurve);
	LarmConstraintHelpers::ClampCurveKeys01(Settings.Swing1.DampingCurve);
	LarmConstraintHelpers::ClampCurveKeys01(Settings.Swing2.StiffnessCurve);
	LarmConstraintHelpers::ClampCurveKeys01(Settings.Swing2.DampingCurve);

#if WITH_EDITOR
	if (AlwaysVisibleDebugComp)
	{
		AlwaysVisibleDebugComp->UpdateBounds();
		AlwaysVisibleDebugComp->MarkRenderStateDirty();
	}
#endif
	if (bIsInitialized)
	{
		PushSettingsToChaos();
		UpdateCustomCallbackRegistration();
	}
}
#endif

static UPrimitiveComponent* FindOwnerPrimitiveByName(const AActor* Owner, FName CompName)
{
	if (!Owner || CompName.IsNone())
	{
		return nullptr;
	}
	TArray<UPrimitiveComponent*> Prims;
	Owner->GetComponents<UPrimitiveComponent>(Prims);
	for (UPrimitiveComponent* Prim : Prims)
	{
		if (Prim && Prim->GetFName() == CompName)
		{
			return Prim;
		}
	}
	return nullptr;
}

UPrimitiveComponent* ULarmConstraint::ResolveBodyA() const
{
	if (OverrideBodyA.IsValid())
	{
		return OverrideBodyA.Get();
	}

	if (BindMode == ELarmConstraintBindMode::ParentAndGrandparent)
	{
		if (CachedGrandparentBody.IsValid())
		{
			return CachedGrandparentBody.Get();
		}
		if (USceneComponent* Parent = GetAttachParent())
		{
			return Cast<UPrimitiveComponent>(Parent->GetAttachParent());
		}
		return nullptr;
	}

	return FindOwnerPrimitiveByName(GetOwner(), BodyAName);
}

UPrimitiveComponent* ULarmConstraint::ResolveBodyB() const
{
	if (OverrideBodyB.IsValid())
	{
		return OverrideBodyB.Get();
	}

	if (BindMode == ELarmConstraintBindMode::ParentAndGrandparent)
	{
		if (CachedParentBody.IsValid())
		{
			return CachedParentBody.Get();
		}
		return Cast<UPrimitiveComponent>(GetAttachParent());
	}

	return FindOwnerPrimitiveByName(GetOwner(), BodyBName);
}

void ULarmConstraint::BindComponents(UPrimitiveComponent* InBodyA, UPrimitiveComponent* InBodyB, FName InBoneA, FName InBoneB)
{
	OverrideBodyA = InBodyA;
	OverrideBodyB = InBodyB;
	BoneNameA = InBoneA;
	BoneNameB = InBoneB;

	if (GetWorld() && GetWorld()->HasBegunPlay())
	{
		InitConstraint();
	}
}

bool ULarmConstraint::ApplyProfile(FName NewProfileName)
{
	FLarmConstraintSettingsData ProfileData;
	if (!ULarmConstraintSettings::GetProfileSettings(NewProfileName, ProfileData))
	{
		return false;
	}
	ProfileName = NewProfileName;
	Settings = ProfileData;
	ApplySettings();
	return true;
}

void ULarmConstraint::SetSettings(const FLarmConstraintSettingsData& NewSettings)
{
	Settings = NewSettings;
	ApplySettings();
}

void ULarmConstraint::ApplySettings()
{
	if (!bIsInitialized)
	{
		return;
	}
	PushSettingsToChaos();
	UpdateCustomCallbackRegistration();
}

void ULarmConstraint::UpdateReferenceFrames()
{
	const FTransform WorldJoint = GetComponentTransform();
	UPrimitiveComponent* CompA = ResolveBodyA();
	UPrimitiveComponent* CompB = ResolveBodyB();

	// Note: UE5 FConstraintInstance Frame1 = Child (BodyB), Frame2 = Parent (BodyA)
	const FTransform FrameBWorld = CompB ? CompB->GetSocketTransform(BoneNameB, RTS_World) : FTransform::Identity;
	const FTransform FrameAWorld = CompA ? CompA->GetSocketTransform(BoneNameA, RTS_World) : FTransform::Identity;

	const FTransform Local1 = WorldJoint.GetRelativeTransform(FrameBWorld);
	const FTransform Local2 = WorldJoint.GetRelativeTransform(FrameAWorld);

	ConstraintInstance.ConstraintBone1 = BoneNameB;
	ConstraintInstance.ConstraintBone2 = BoneNameA;

	ConstraintInstance.Pos1 = Local1.GetLocation();
	ConstraintInstance.PriAxis1 = Local1.GetUnitAxis(EAxis::X);
	ConstraintInstance.SecAxis1 = Local1.GetUnitAxis(EAxis::Y);

	ConstraintInstance.Pos2 = Local2.GetLocation();
	ConstraintInstance.PriAxis2 = Local2.GetUnitAxis(EAxis::X);
	ConstraintInstance.SecAxis2 = Local2.GetUnitAxis(EAxis::Y);
}

void ULarmConstraint::InitConstraint()
{
	TermConstraint();

	UPrimitiveComponent* CompA = ResolveBodyA();
	UPrimitiveComponent* CompB = ResolveBodyB();
	if (!CompA || !CompB)
	{
		UE_LOG(LogTemp, Warning, TEXT("[LarmConstraint '%s'] Missing BodyA (%s) or BodyB (%s) — skipping constraint creation so it does NOT pin the part to the sky!"),
			*GetName(),
			CompA ? *CompA->GetName() : TEXT("NULL"),
			CompB ? *CompB->GetName() : TEXT("NULL"));
		return;
	}

	UpdateReferenceFrames();
	PushSettingsToChaos();

	FBodyInstance* BodyInstA = CompA ? CompA->GetBodyInstance(BoneNameA) : nullptr;
	FBodyInstance* BodyInstB = CompB ? CompB->GetBodyInstance(BoneNameB) : nullptr;

	Chaos::FPhysicsObject* Obj1 = (BodyInstB && BodyInstB->IsValidBodyInstance()) ? BodyInstB->GetPhysicsActor()->GetPhysicsObject() : (CompB ? CompB->GetPhysicsObjectByName(BoneNameB) : nullptr);
	Chaos::FPhysicsObject* Obj2 = (BodyInstA && BodyInstA->IsValidBodyInstance()) ? BodyInstA->GetPhysicsActor()->GetPhysicsObject() : (CompA ? CompA->GetPhysicsObjectByName(BoneNameA) : nullptr);

	if (!Obj1 || !Obj2)
	{
		UE_LOG(LogTemp, Warning, TEXT("[LarmConstraint '%s'] BodyA or BodyB has no valid physics object — skipping constraint creation!"), *GetName());
		return;
	}

	ConstraintInstance.SetConstraintViolatedDelegate(FOnConstraintViolated::CreateUObject(this, &ULarmConstraint::HandleConstraintViolated));

	ConstraintInstance.InitConstraint(Obj1, Obj2, 1.0f, this, FOnConstraintBroken::CreateUObject(this, &ULarmConstraint::HandleConstraintBroken));

	bIsBroken = false;
	bIsInitialized = true;

	PushSettingsToChaos();
	UpdateCustomCallbackRegistration();
}

void ULarmConstraint::TermConstraint()
{
	UnregisterCustomCallback();
	if (bIsInitialized)
	{
		ConstraintInstance.TermConstraint();
		bIsInitialized = false;
	}
}

void ULarmConstraint::PushSettingsToChaos()
{
	FConstraintProfileProperties& P = ConstraintInstance.ProfileInstance;

	// Linear Limits (outer envelope = max of Limited axes; per-axis tighter walls enforced in callback!)
	const float MaxLinearLimit = Settings.GetMaxLinearLimit();
	P.LinearLimit.Limit = MaxLinearLimit;
	P.LinearLimit.XMotion = Settings.LinearX.GetMotion();
	P.LinearLimit.YMotion = Settings.LinearY.GetMotion();
	P.LinearLimit.ZMotion = Settings.LinearZ.GetMotion();
	P.LinearLimit.bSoftConstraint = Settings.bSoftLinearLimit;
	P.LinearLimit.Stiffness = Settings.SoftLinearStiffness;
	P.LinearLimit.Damping = Settings.SoftLinearDamping;
	P.LinearLimit.Restitution = Settings.LinearRestitution;
	P.LinearLimit.ContactDistance = Settings.LinearContactDistance;

	// Linear Drives (base = average of compression/rebound; callback handles exact split!)
	P.LinearDrive.PositionTarget = Settings.LinearPositionTarget;
	P.LinearDrive.VelocityTarget = Settings.LinearVelocityTarget;
	P.LinearDrive.bAccelerationMode = (Settings.LinearForceMode == ELarmDriveForceMode::Acceleration);

	const UPrimitiveComponent* CompA = ResolveBodyA();
	const UPrimitiveComponent* CompB = ResolveBodyB();
	bool bADyn = false, bBDyn = false;
	const double MassA = LarmConstraintHelpers::GetBodyMassSafe(CompA, BoneNameA, bADyn);
	const double MassB = LarmConstraintHelpers::GetBodyMassSafe(CompB, BoneNameB, bBDyn);
	const bool bLinAccel = (Settings.LinearForceMode == ELarmDriveForceMode::Acceleration);
	const bool bAngAccel = (Settings.AngularForceMode == ELarmDriveForceMode::Acceleration);
	const double EffMassLin = LarmConstraintHelpers::ComputeEffectiveMass(MassA, MassB, bADyn && Settings.ParentInvMassScale > KINDA_SMALL_NUMBER, bLinAccel);

	auto FillLinearDrive = [EffMassLin](FConstraintDrive& Drive, const FLarmLinearAxisSettings& Src)
	{
		const double EffK = Src.Stiffness * LarmConstraintHelpers::StiffnessScale;
		const double AvgZeta = 0.5 * (Src.CompressionDamping + Src.ReboundDamping);
		Drive.bEnablePositionDrive = Src.bEnablePositionDrive;
		Drive.bEnableVelocityDrive = Src.bEnableVelocityDrive;
		Drive.Stiffness = static_cast<float>(EffK);
		Drive.Damping = static_cast<float>(LarmConstraintHelpers::ZetaToDamping(AvgZeta, EffK, EffMassLin));
		Drive.MaxForce = Src.MaxForce;
	};
	FillLinearDrive(P.LinearDrive.XDrive, Settings.LinearX);
	FillLinearDrive(P.LinearDrive.YDrive, Settings.LinearY);
	FillLinearDrive(P.LinearDrive.ZDrive, Settings.LinearZ);

	// Angular Limits
	P.TwistLimit.TwistMotion = Settings.Twist.GetMotion();
	P.TwistLimit.TwistLimitDegrees = Settings.Twist.LimitDegrees;
	P.TwistLimit.bSoftConstraint = Settings.bSoftTwistLimit;
	P.TwistLimit.Stiffness = Settings.SoftTwistStiffness;
	P.TwistLimit.Damping = Settings.SoftTwistDamping;

	P.ConeLimit.Swing1Motion = Settings.Swing1.GetMotion();
	P.ConeLimit.Swing1LimitDegrees = Settings.Swing1.LimitDegrees;
	P.ConeLimit.Swing2Motion = Settings.Swing2.GetMotion();
	P.ConeLimit.Swing2LimitDegrees = Settings.Swing2.LimitDegrees;
	P.ConeLimit.bSoftConstraint = Settings.bSoftSwingLimit;
	P.ConeLimit.Stiffness = Settings.SoftSwingStiffness;
	P.ConeLimit.Damping = Settings.SoftSwingDamping;

	ConstraintInstance.AngularRotationOffset = Settings.AngularLimitOffset;

	// Angular Drives (use TwistAndSwing so locked axes never silently kill SLERP!)
	P.AngularDrive.AngularDriveMode = EAngularDriveMode::TwistAndSwing;
	P.AngularDrive.OrientationTarget = Settings.AngularOrientationTarget;
	P.AngularDrive.AngularVelocityTarget = Settings.AngularVelocityTarget;
	P.AngularDrive.bAccelerationMode = (Settings.AngularForceMode == ELarmDriveForceMode::Acceleration);

	auto FillAngularDrive = [&](FConstraintDrive& Drive, const FLarmAngularAxisSettings& Src, int32 AxisIdx)
	{
		bool bIADyn = false, bIBDyn = false;
		const double IA = LarmConstraintHelpers::GetBodyInertiaSafe(CompA, BoneNameA, AxisIdx, bIADyn);
		const double IB = LarmConstraintHelpers::GetBodyInertiaSafe(CompB, BoneNameB, AxisIdx, bIBDyn);
		const double EffI = LarmConstraintHelpers::ComputeEffectiveMass(IA, IB, bIADyn && Settings.ParentInvMassScale > KINDA_SMALL_NUMBER, bAngAccel);
		const double EffK = Src.Stiffness * LarmConstraintHelpers::StiffnessScale;
		const double AvgZeta = 0.5 * (Src.CompressionDamping + Src.ReboundDamping);

		Drive.bEnablePositionDrive = Src.bEnablePositionDrive;
		Drive.bEnableVelocityDrive = Src.bEnableVelocityDrive;
		Drive.Stiffness = static_cast<float>(EffK);
		Drive.Damping = static_cast<float>(LarmConstraintHelpers::ZetaToDamping(AvgZeta, EffK, EffI));
		Drive.MaxForce = Src.MaxTorque;
	};
	FillAngularDrive(P.AngularDrive.TwistDrive, Settings.Twist, 0);
	// Swing drive uses max of Swing1/Swing2 for Chaos base drive; callback handles per-axis delta
	{
		bool bIADyn = false, bIBDyn = false;
		const double IA = LarmConstraintHelpers::GetBodyInertiaSafe(CompA, BoneNameA, 1, bIADyn);
		const double IB = LarmConstraintHelpers::GetBodyInertiaSafe(CompB, BoneNameB, 1, bIBDyn);
		const double EffI = LarmConstraintHelpers::ComputeEffectiveMass(IA, IB, bIADyn && Settings.ParentInvMassScale > KINDA_SMALL_NUMBER, bAngAccel);
		const double MaxK = FMath::Max(Settings.Swing1.Stiffness, Settings.Swing2.Stiffness) * LarmConstraintHelpers::AngularStiffnessScale;
		const double AvgZeta = 0.5 * (FMath::Max(Settings.Swing1.CompressionDamping, Settings.Swing2.CompressionDamping) + FMath::Max(Settings.Swing1.ReboundDamping, Settings.Swing2.ReboundDamping));
		P.AngularDrive.SwingDrive.bEnablePositionDrive = Settings.Swing1.bEnablePositionDrive || Settings.Swing2.bEnablePositionDrive;
		P.AngularDrive.SwingDrive.bEnableVelocityDrive = Settings.Swing1.bEnableVelocityDrive || Settings.Swing2.bEnableVelocityDrive;
		P.AngularDrive.SwingDrive.Stiffness = static_cast<float>(MaxK);
		P.AngularDrive.SwingDrive.Damping = static_cast<float>(LarmConstraintHelpers::ZetaToDamping(AvgZeta, MaxK, EffI));
		P.AngularDrive.SwingDrive.MaxForce = FMath::Max(Settings.Swing1.MaxTorque, Settings.Swing2.MaxTorque);
	}

	// Stability & Hidden Chaos Settings (always cut ShockPropagation & Projection!)
	P.bDisableCollision = Settings.bDisableCollision;
	P.bEnableMassConditioning = Settings.bEnableMassConditioning;
	P.bParentDominates = (Settings.ParentInvMassScale <= KINDA_SMALL_NUMBER);
	P.ContactTransferScale = Settings.ContactTransferScale;
	P.bUseLinearJointSolver = Settings.bUseLinearJointSolver;
	P.bEnableProjection = false;
	P.bEnableShockPropagation = false;

	// Breakable
	P.bLinearBreakable = Settings.bLinearBreakable;
	P.LinearBreakThreshold = Settings.LinearBreakThreshold;
	P.bAngularBreakable = Settings.bAngularBreakable;
	P.AngularBreakThreshold = Settings.AngularBreakThreshold;

	// Plasticity
	P.bLinearPlasticity = Settings.bLinearPlasticity;
	P.LinearPlasticityThreshold = Settings.LinearPlasticityThreshold;
	P.LinearPlasticityType = Settings.LinearPlasticityType;
	P.bAngularPlasticity = Settings.bAngularPlasticity;
	P.AngularPlasticityThreshold = Settings.AngularPlasticityThreshold;

	// Push to live Chaos joint if already initialized
	if (bIsInitialized && ConstraintInstance.ConstraintHandle.IsValid())
	{
		FPhysicsCommand::ExecuteWrite(ConstraintInstance.ConstraintHandle, [&](const FPhysicsConstraintHandle& Handle)
		{
			P.Update_AssumesLocked(Handle, ConstraintInstance.AverageMass, 1.0f, false);

			if (Chaos::FJointConstraint* Joint = static_cast<Chaos::FJointConstraint*>(Handle.Constraint))
			{
				// Hidden Chaos feature: continuous ParentInvMassScale (0.0..1.0)!
				Joint->SetParentInvMassScale(FMath::Clamp(Settings.ParentInvMassScale, 0.0f, 1.0f));
				Joint->SetLinearViolationCallbackThreshold(Settings.LinearViolationThreshold);
				Joint->SetAngularViolationCallbackThreshold(FMath::DegreesToRadians(Settings.AngularViolationThreshold));
			}
		});
	}
}

void ULarmConstraint::UpdateCustomCallbackRegistration()
{
	if (!bIsInitialized || !Settings.NeedsCustomCallback())
	{
		UnregisterCustomCallback();
		return;
	}

	FPhysScene* PhysScene = GetWorld() ? GetWorld()->GetPhysicsScene() : nullptr;
	if (!PhysScene)
	{
		return;
	}

	Chaos::FPhysicsSolver* Solver = PhysScene->GetSolver();
	if (!Solver)
	{
		return;
	}

	if (!SimCallback)
	{
		SimCallback = Solver->CreateAndRegisterSimCallbackObject_External<FLarmConstraintSimCallback>();
	}

	PushCallbackInput();
}

void ULarmConstraint::PushCallbackInput()
{
	if (!SimCallback)
	{
		return;
	}

	UPrimitiveComponent* CompA = ResolveBodyA();
	UPrimitiveComponent* CompB = ResolveBodyB();
	if (!CompB)
	{
		return;
	}

	FLarmConstraintSimInput* Input = SimCallback->GetProducerInputData_External();
	Input->bValid = true;
	Input->bLinearAccelMode = (Settings.LinearForceMode == ELarmDriveForceMode::Acceleration);
	Input->bAngularAccelMode = (Settings.AngularForceMode == ELarmDriveForceMode::Acceleration);

	if (CompA)
	{
		if (FBodyInstance* BIA = CompA->GetBodyInstance(BoneNameA))
		{
			if (const auto* HandleA = BIA->GetPhysicsActorHandle())
			{
				Input->BodyAIdx = HandleA->GetGameThreadAPI().UniqueIdx();
			}
		}
	}

	if (FBodyInstance* BIB = CompB->GetBodyInstance(BoneNameB))
	{
		if (const auto* HandleB = BIB->GetPhysicsActorHandle())
		{
			Input->BodyBIdx = HandleB->GetGameThreadAPI().UniqueIdx();
		}
	}

	Input->LocalFrameA = FTransform(FRotationMatrix::MakeFromXY(ConstraintInstance.PriAxis2, ConstraintInstance.SecAxis2).ToQuat(), ConstraintInstance.Pos2);
	Input->LocalFrameB = FTransform(FRotationMatrix::MakeFromXY(ConstraintInstance.PriAxis1, ConstraintInstance.SecAxis1).ToQuat(), ConstraintInstance.Pos1);
	Input->LinearTargetPos = Settings.LinearPositionTarget;
	Input->LinearTargetVel = Settings.LinearVelocityTarget;
	Input->AngularTargetRot = Settings.AngularOrientationTarget.Quaternion();
	Input->AngularTargetVel = Settings.AngularVelocityTarget * TWO_PI;

	bool bADynCB = false, bBDynCB = false;
	const double MassACB = LarmConstraintHelpers::GetBodyMassSafe(CompA, BoneNameA, bADynCB);
	const double MassBCB = LarmConstraintHelpers::GetBodyMassSafe(CompB, BoneNameB, bBDynCB);
	const double EffMassLinCB = LarmConstraintHelpers::ComputeEffectiveMass(MassACB, MassBCB, bADynCB && Settings.ParentInvMassScale > KINDA_SMALL_NUMBER, Input->bLinearAccelMode);

	const float MaxSharedLimit = Settings.GetMaxLinearLimit();
	const FLarmLinearAxisSettings* LinArr[3] = { &Settings.LinearX, &Settings.LinearY, &Settings.LinearZ };
	for (int32 i = 0; i < 3; ++i)
	{
		const FLarmLinearAxisSettings& S = *LinArr[i];
		FLarmAxisCallbackData& Out = Input->LinearAxes[i];
		const double EffK = S.Stiffness * LarmConstraintHelpers::StiffnessScale;
		const double CompC = LarmConstraintHelpers::ZetaToDamping(S.CompressionDamping, EffK, EffMassLinCB);
		const double RebC = LarmConstraintHelpers::ZetaToDamping(S.ReboundDamping, EffK, EffMassLinCB);
		Out.bActive = S.NeedsCustomCallback(MaxSharedLimit);
		Out.bEnablePos = S.bEnablePositionDrive;
		Out.bEnableVel = S.bEnableVelocityDrive;
		Out.bLimited = S.bLimited;
		Out.bEnforcePerAxisLimit = S.bLimited && (S.Limit + KINDA_SMALL_NUMBER < MaxSharedLimit);
		Out.Limit = S.Limit;
		Out.SoftLimitK = Settings.SoftLinearStiffness * LarmConstraintHelpers::StiffnessScale;
		Out.SoftLimitC = static_cast<float>(LarmConstraintHelpers::ZetaToDamping(Settings.SoftLinearDamping, Out.SoftLimitK, EffMassLinCB));
		Out.BaseK = static_cast<float>(EffK);
		Out.BaseC = static_cast<float>(0.5 * (CompC + RebC));
		Out.CompressionC = static_cast<float>(CompC);
		Out.ReboundC = static_cast<float>(RebC);
		Out.MaxForce = S.MaxForce;
		Out.StiffnessLUT = LarmConstraintHelpers::BakeCurve(S.StiffnessCurve, S.bUseCurves);
		Out.DampingLUT = LarmConstraintHelpers::BakeCurve(S.DampingCurve, S.bUseCurves);
	}

	const FLarmAngularAxisSettings* AngArr[3] = { &Settings.Twist, &Settings.Swing1, &Settings.Swing2 };
	for (int32 i = 0; i < 3; ++i)
	{
		const FLarmAngularAxisSettings& S = *AngArr[i];
		FLarmAxisCallbackData& Out = Input->AngularAxes[i];
		bool bIADyn = false, bIBDyn = false;
		const double IA = LarmConstraintHelpers::GetBodyInertiaSafe(CompA, BoneNameA, i, bIADyn);
		const double IB = LarmConstraintHelpers::GetBodyInertiaSafe(CompB, BoneNameB, i, bIBDyn);
		const double EffI = LarmConstraintHelpers::ComputeEffectiveMass(IA, IB, bIADyn && Settings.ParentInvMassScale > KINDA_SMALL_NUMBER, Input->bAngularAccelMode);
		const double EffK = S.Stiffness * LarmConstraintHelpers::StiffnessScale;
		const double CompC = LarmConstraintHelpers::ZetaToDamping(S.CompressionDamping, EffK, EffI);
		const double RebC = LarmConstraintHelpers::ZetaToDamping(S.ReboundDamping, EffK, EffI);
		Out.bActive = S.NeedsCustomCallback();
		Out.bEnablePos = S.bEnablePositionDrive;
		Out.bEnableVel = S.bEnableVelocityDrive;
		Out.bLimited = S.bLimited;
		Out.bEnforcePerAxisLimit = false;
		Out.Limit = FMath::DegreesToRadians(S.LimitDegrees);
		Out.SoftLimitK = 0.0f;
		Out.SoftLimitC = 0.0f;
		Out.BaseK = static_cast<float>(EffK);
		Out.BaseC = static_cast<float>(0.5 * (CompC + RebC));
		Out.CompressionC = static_cast<float>(CompC);
		Out.ReboundC = static_cast<float>(RebC);
		Out.MaxForce = S.MaxTorque;
		Out.StiffnessLUT = LarmConstraintHelpers::BakeCurve(S.StiffnessCurve, S.bUseCurves);
		Out.DampingLUT = LarmConstraintHelpers::BakeCurve(S.DampingCurve, S.bUseCurves);
	}
}

void ULarmConstraint::UnregisterCustomCallback()
{
	if (SimCallback)
	{
		if (Chaos::FPhysicsSolverBase* Solver = SimCallback->GetSolver())
		{
			Solver->UnregisterAndFreeSimCallbackObject_External(SimCallback);
		}
		SimCallback = nullptr;
	}
}

void ULarmConstraint::HandleConstraintBroken(int32 ConstraintIndex)
{
	bIsBroken = true;
	UnregisterCustomCallback();
	OnConstraintBroken.Broadcast(this);
}

void ULarmConstraint::HandlePlasticDeformation(int32 ConstraintIndex)
{
	OnPlasticDeformation.Broadcast(this);
}

void ULarmConstraint::HandleConstraintViolated(int32 ConstraintIndex, float LinearViolation, float AngularViolation)
{
	OnConstraintViolated.Broadcast(this, LinearViolation, FMath::RadiansToDegrees(AngularViolation));
}

// --- Runtime Setters ---
void ULarmConstraint::SetLinearAxisSettings(EAxis::Type Axis, const FLarmLinearAxisSettings& AxisSettings)
{
	if (Axis == EAxis::X) Settings.LinearX = AxisSettings;
	else if (Axis == EAxis::Y) Settings.LinearY = AxisSettings;
	else if (Axis == EAxis::Z) Settings.LinearZ = AxisSettings;
	ApplySettings();
}

void ULarmConstraint::SetAngularAxisSettings(EAxis::Type Axis, const FLarmAngularAxisSettings& AxisSettings)
{
	if (Axis == EAxis::X) Settings.Twist = AxisSettings;
	else if (Axis == EAxis::Y) Settings.Swing1 = AxisSettings;
	else if (Axis == EAxis::Z) Settings.Swing2 = AxisSettings;
	ApplySettings();
}

void ULarmConstraint::SetLinearLimit(EAxis::Type Axis, float NewLimitCm)
{
	const float Clamped = FMath::Max(0.0f, NewLimitCm);
	if (Axis == EAxis::X) Settings.LinearX.Limit = Clamped;
	else if (Axis == EAxis::Y) Settings.LinearY.Limit = Clamped;
	else if (Axis == EAxis::Z) Settings.LinearZ.Limit = Clamped;
	ApplySettings();
}

void ULarmConstraint::SetLinearTargetPosition(FVector TargetCm)
{
	Settings.LinearPositionTarget = TargetCm;
	ApplySettings();
}

void ULarmConstraint::SetRideHeightOffset(float OffsetZCm)
{
	Settings.LinearPositionTarget.Z = OffsetZCm;
	ApplySettings();
}

void ULarmConstraint::SetLinearTargetVelocity(FVector TargetVelocity)
{
	Settings.LinearVelocityTarget = TargetVelocity;
	ApplySettings();
}

void ULarmConstraint::SetAngularTargetOrientation(FRotator TargetDegrees)
{
	Settings.AngularOrientationTarget = TargetDegrees;
	ApplySettings();
}

void ULarmConstraint::SetAngularTargetVelocity(FVector TargetVelocityRevPerSec)
{
	Settings.AngularVelocityTarget = TargetVelocityRevPerSec;
	ApplySettings();
}

void ULarmConstraint::SetParentInvMassScale(float Scale)
{
	Settings.ParentInvMassScale = FMath::Clamp(Scale, 0.0f, 1.0f);
	ApplySettings();
}

void ULarmConstraint::SetMassConditioningEnabled(bool bEnabled)
{
	Settings.bEnableMassConditioning = bEnabled;
	ApplySettings();
}

void ULarmConstraint::SetBreakable(bool bLinear, float LinearThreshold, bool bAngular, float AngularThreshold)
{
	Settings.bLinearBreakable = bLinear;
	Settings.LinearBreakThreshold = FMath::Max(0.0f, LinearThreshold);
	Settings.bAngularBreakable = bAngular;
	Settings.AngularBreakThreshold = FMath::Max(0.0f, AngularThreshold);
	ApplySettings();
}

void ULarmConstraint::SetPlasticity(bool bLinear, float LinearThreshold, bool bAngular, float AngularThreshold)
{
	Settings.bLinearPlasticity = bLinear;
	Settings.LinearPlasticityThreshold = FMath::Max(0.0f, LinearThreshold);
	Settings.bAngularPlasticity = bAngular;
	Settings.AngularPlasticityThreshold = FMath::Max(0.0f, AngularThreshold);
	ApplySettings();
}

void ULarmConstraint::SetViolationThresholds(float LinearCm, float AngularDegrees)
{
	Settings.LinearViolationThreshold = FMath::Max(0.0f, LinearCm);
	Settings.AngularViolationThreshold = FMath::Max(0.0f, AngularDegrees);
	ApplySettings();
}

void ULarmConstraint::BreakConstraint()
{
	if (!bIsBroken && bIsInitialized)
	{
		bIsBroken = true;
		TermConstraint();
		OnConstraintBroken.Broadcast(this);
	}
}

// --- Live Telemetry Getters ---
FVector ULarmConstraint::GetLinearOffset() const
{
	const UPrimitiveComponent* CompA = ResolveBodyA();
	const UPrimitiveComponent* CompB = ResolveBodyB();
	if (!CompB)
	{
		return FVector::ZeroVector;
	}

	const FTransform FrameAWorld = CompA ? (FTransform(FRotationMatrix::MakeFromXY(ConstraintInstance.PriAxis2, ConstraintInstance.SecAxis2).ToQuat(), ConstraintInstance.Pos2) * CompA->GetSocketTransform(BoneNameA, RTS_World)) : GetComponentTransform();
	const FTransform FrameBWorld = FTransform(FRotationMatrix::MakeFromXY(ConstraintInstance.PriAxis1, ConstraintInstance.SecAxis1).ToQuat(), ConstraintInstance.Pos1) * CompB->GetSocketTransform(BoneNameB, RTS_World);

	return FrameAWorld.InverseTransformPosition(FrameBWorld.GetLocation());
}

float ULarmConstraint::GetNormalizedCompression(EAxis::Type Axis) const
{
	const float AxisLimit = (Axis == EAxis::X) ? Settings.LinearX.Limit
		: ((Axis == EAxis::Y) ? Settings.LinearY.Limit : Settings.LinearZ.Limit);
	if (AxisLimit <= KINDA_SMALL_NUMBER)
	{
		return 0.0f;
	}
	const FVector Offset = GetLinearOffset();
	const float Val = (Axis == EAxis::X) ? Offset.X : ((Axis == EAxis::Y) ? Offset.Y : Offset.Z);
	return FMath::Clamp(FMath::Abs(Val) / AxisLimit, 0.0f, 1.0f);
}

void ULarmConstraint::GetConstraintForce(FVector& OutLinearForce, FVector& OutAngularForce) const
{
	OutLinearForce = FVector::ZeroVector;
	OutAngularForce = FVector::ZeroVector;
	if (!bIsBroken && bIsInitialized)
	{
		ConstraintInstance.GetConstraintForce(OutLinearForce, OutAngularForce);
	}
}
