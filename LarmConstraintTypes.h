// Copyright LARM. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Curves/CurveFloat.h"
#include "Curves/RichCurve.h"
#include "Engine/EngineTypes.h"
#include "PhysicsEngine/ConstraintTypes.h"
#include "LarmConstraintTypes.generated.h"

/** How ULarmConstraint finds its two rigid bodies (Body A = Parent, Body B = Child). */
UENUM(BlueprintType)
enum class ELarmConstraintBindMode : uint8
{
	/** Default & zero-ambiguity: BodyB = AttachParent (wheel/bumper), BodyA = Grandparent (chassis/frame). Just drop LarmConstraint under the child part! */
	ParentAndGrandparent UMETA(DisplayName = "Parent & Grandparent (Default)"),

	/** Manual component dropdown / BindComponents(BodyA, BodyB) node (for non-hierarchy links like sway bars or tow hitches). */
	Manual UMETA(DisplayName = "Manual / Dropdown")
};

/** Force scaling mode for spring/damper drives. */
UENUM(BlueprintType)
enum class ELarmDriveForceMode : uint8
{
	/** Auto-scales stiffness/damping by mass (easier to tune across different vehicle weights). */
	Acceleration UMETA(DisplayName = "Acceleration (Mass-Independent)"),

	/** Raw physical force/torque (heavier cargo naturally sags springs more). */
	Force UMETA(DisplayName = "Force (Raw Physics)")
};

/** Per-axis linear motion (3 checkboxes), independent limit, spring, shock damping, and inline curve. */
USTRUCT(BlueprintType)
struct LARM_API FLarmLinearAxisSettings
{
	GENERATED_BODY()

	FLarmLinearAxisSettings()
	{
		InitCurve01(StiffnessCurve);
		InitCurve01(DampingCurve);
	}

	static void InitCurve01(FRuntimeFloatCurve& Curve)
	{
		FRichCurve* RC = Curve.GetRichCurve();
		if (RC && RC->GetNumKeys() == 0)
		{
			RC->AddKey(0.0f, 1.0f);
			RC->AddKey(1.0f, 1.0f);
		}
	}

	// --- 3 Mutually-Exclusive Motion Checkboxes (No Dropdown!) ---
	/** Slide freely with no limit along this axis. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Motion")
	bool bFree = false;

	/** Welded shut — no movement allowed along this axis. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Motion")
	bool bLocked = true;

	/** Bounded by this axis's own Limit distance (cm). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Motion")
	bool bLimited = false;

	/** Independent linear limit distance (cm) for THIS axis (used when bLimited is checked). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear", meta = (ClampMin = "0.0", EditCondition = "bLimited", EditConditionHides))
	float Limit = 20.0f;

	/** Enable position spring drive along this axis. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear", meta = (EditCondition = "!bLocked", EditConditionHides))
	bool bEnablePositionDrive = false;

	/** Enable velocity motor drive along this axis. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear", meta = (EditCondition = "!bLocked", EditConditionHides))
	bool bEnableVelocityDrive = false;

	/** Spring stiffness (K). Direct value (1.0x). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear", meta = (ClampMin = "0.0", EditCondition = "!bLocked && bEnablePositionDrive", EditConditionHides))
	float Stiffness = 40.0f;

	/** Shock damping ratio (Zeta) when compressing. c = Zeta * 2 * sqrt(K_eff * M_eff). 1.0 = critical, <1 = bouncy, >1 = stiff. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear", meta = (ClampMin = "0.0", EditCondition = "!bLocked && (bEnablePositionDrive || bEnableVelocityDrive)", EditConditionHides))
	float CompressionDamping = 0.7f;

	/** Shock damping ratio (Zeta) when rebounding. c = Zeta * 2 * sqrt(K_eff * M_eff). 1.0 = critical, <1 = bouncy, >1 = stiff. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear", meta = (ClampMin = "0.0", EditCondition = "!bLocked && (bEnablePositionDrive || bEnableVelocityDrive)", EditConditionHides))
	float ReboundDamping = 0.7f;

	/** Max force applied by this axis drive (0 = unlimited). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear", meta = (ClampMin = "0.0", EditCondition = "!bLocked && (bEnablePositionDrive || bEnableVelocityDrive)", EditConditionHides))
	float MaxForce = 0.0f;

	/** Enable inline stiffness & damping multiplier curves over normalized travel [0..1] (x_current / Limit). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear|Curves", meta = (EditCondition = "bLimited && bEnablePositionDrive", EditConditionHides))
	bool bUseCurves = false;

	/** Multiplier curve for Stiffness (K). X is clamped to [0..1] (normalized travel), Y = multiplier (1.0 = base K). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear|Curves", meta = (EditCondition = "bUseCurves && bLimited && bEnablePositionDrive", EditConditionHides))
	FRuntimeFloatCurve StiffnessCurve;

	/** Multiplier curve for Damping (C). X is clamped to [0..1] (normalized travel), Y = multiplier (1.0 = base C). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear|Curves", meta = (EditCondition = "bUseCurves && bLimited && (bEnablePositionDrive || bEnableVelocityDrive)", EditConditionHides))
	FRuntimeFloatCurve DampingCurve;

	ELinearConstraintMotion GetMotion() const
	{
		if (bFree) return LCM_Free;
		if (bLimited) return LCM_Limited;
		return LCM_Locked;
	}

	void SetMotion(ELinearConstraintMotion InMotion)
	{
		bFree = (InMotion == LCM_Free);
		bLocked = (InMotion == LCM_Locked);
		bLimited = (InMotion == LCM_Limited);
	}

	bool NeedsCustomCallback(float MaxSharedLimit) const
	{
		if (bLocked)
		{
			return false;
		}
		// Per-axis linear limit tighter than the shared Chaos envelope needs the callback soft-wall!
		const bool bNeedsPerAxisLimit = bLimited && (Limit + KINDA_SMALL_NUMBER < MaxSharedLimit);
		const bool bHasDrive = bEnablePositionDrive || bEnableVelocityDrive;
		const bool bAsymmetricDamping = bHasDrive && !FMath::IsNearlyEqual(CompressionDamping, ReboundDamping, 0.01f);
		const bool bHasCurve = bUseCurves && bLimited && bEnablePositionDrive;
		return bNeedsPerAxisLimit || bAsymmetricDamping || bHasCurve;
	}
};

/** Per-axis angular motion (3 checkboxes), limit, spring, shock damping, and inline curve. */
USTRUCT(BlueprintType)
struct LARM_API FLarmAngularAxisSettings
{
	GENERATED_BODY()

	FLarmAngularAxisSettings()
	{
		FLarmLinearAxisSettings::InitCurve01(StiffnessCurve);
		FLarmLinearAxisSettings::InitCurve01(DampingCurve);
	}

	// --- 3 Mutually-Exclusive Motion Checkboxes (No Dropdown!) ---
	/** Rotate freely with no angle limit. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Motion")
	bool bFree = false;

	/** Welded shut — no rotation allowed around this axis. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Motion")
	bool bLocked = true;

	/** Bounded by LimitDegrees (-Limit to +Limit). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Motion")
	bool bLimited = false;

	/** Symmetric angle limit in degrees (0..180). Values < 5 deg are treated by Chaos as locked. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular", meta = (ClampMin = "0.0", ClampMax = "180.0", EditCondition = "bLimited", EditConditionHides))
	float LimitDegrees = 45.0f;

	/** Enable angular position spring drive around this axis. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular", meta = (EditCondition = "!bLocked", EditConditionHides))
	bool bEnablePositionDrive = false;

	/** Enable angular velocity motor drive around this axis. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular", meta = (EditCondition = "!bLocked", EditConditionHides))
	bool bEnableVelocityDrive = false;

	/** Angular spring stiffness (K). Multiplied by 1,000,000 internally (cm^2 inertia scale) so you tune small numbers! */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular", meta = (ClampMin = "0.0", EditCondition = "!bLocked && bEnablePositionDrive", EditConditionHides))
	float Stiffness = 50.0f;

	/** Angular damping ratio (Zeta) when compressing. c = Zeta * 2 * sqrt(K_eff * I_eff). 1.0 = critical, <1 = bouncy, >1 = stiff. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular", meta = (ClampMin = "0.0", EditCondition = "!bLocked && (bEnablePositionDrive || bEnableVelocityDrive)", EditConditionHides))
	float CompressionDamping = 0.7f;

	/** Angular damping ratio (Zeta) when rebounding. c = Zeta * 2 * sqrt(K_eff * I_eff). 1.0 = critical, <1 = bouncy, >1 = stiff. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular", meta = (ClampMin = "0.0", EditCondition = "!bLocked && (bEnablePositionDrive || bEnableVelocityDrive)", EditConditionHides))
	float ReboundDamping = 0.7f;

	/** Max torque applied by this axis drive (0 = unlimited). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular", meta = (ClampMin = "0.0", EditCondition = "!bLocked && (bEnablePositionDrive || bEnableVelocityDrive)", EditConditionHides))
	float MaxTorque = 0.0f;

	/** Enable inline stiffness & damping multiplier curves over normalized angle [0..1] (|angle| / LimitDegrees). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular|Curves", meta = (EditCondition = "bLimited && bEnablePositionDrive", EditConditionHides))
	bool bUseCurves = false;

	/** Multiplier curve for Stiffness (K). X is clamped to [0..1] (normalized angle), Y = multiplier (1.0 = base K). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular|Curves", meta = (EditCondition = "bUseCurves && bLimited && bEnablePositionDrive", EditConditionHides))
	FRuntimeFloatCurve StiffnessCurve;

	/** Multiplier curve for Damping (C). X is clamped to [0..1] (normalized angle), Y = multiplier (1.0 = base C). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular|Curves", meta = (EditCondition = "bUseCurves && bLimited && (bEnablePositionDrive || bEnableVelocityDrive)", EditConditionHides))
	FRuntimeFloatCurve DampingCurve;

	EAngularConstraintMotion GetMotion() const
	{
		if (bFree) return ACM_Free;
		if (bLimited) return ACM_Limited;
		return ACM_Locked;
	}

	void SetMotion(EAngularConstraintMotion InMotion)
	{
		bFree = (InMotion == ACM_Free);
		bLocked = (InMotion == ACM_Locked);
		bLimited = (InMotion == ACM_Limited);
	}

	bool NeedsCustomCallback() const
	{
		if (bLocked || (!bEnablePositionDrive && !bEnableVelocityDrive))
		{
			return false;
		}
		const bool bAsymmetricDamping = !FMath::IsNearlyEqual(CompressionDamping, ReboundDamping, 0.01f);
		return bAsymmetricDamping || (bUseCurves && bLimited && bEnablePositionDrive);
	}
};

/** Full configuration data for a ULarmConstraint (used both inline on the component and in saved Profiles). */
USTRUCT(BlueprintType)
struct LARM_API FLarmConstraintSettingsData
{
	GENERATED_BODY()

	// --- Linear (Independent X, Y, Z Limits!) ---
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear")
	FLarmLinearAxisSettings LinearX;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear")
	FLarmLinearAxisSettings LinearY;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear")
	FLarmLinearAxisSettings LinearZ;

	/** Target position offset (cm) in the joint frame for linear position drives. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear|Targets")
	FVector LinearPositionTarget = FVector::ZeroVector;

	/** Target velocity (cm/s) in the joint frame for linear velocity drives. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear|Targets")
	FVector LinearVelocityTarget = FVector::ZeroVector;

	/** Force mode uses raw physical forces so heavier cargo naturally sags suspension (default). Acceleration mode auto-scales by mass. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear|Targets")
	ELarmDriveForceMode LinearForceMode = ELarmDriveForceMode::Force;

	/** Soft bump-stop behavior when hitting linear limits (also powers per-axis soft walls when XYZ limits differ). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear|SoftLimit")
	bool bSoftLinearLimit = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear|SoftLimit", meta = (ClampMin = "0.0"))
	float SoftLinearStiffness = 150.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear|SoftLimit", meta = (ClampMin = "0.0"))
	float SoftLinearDamping = 18.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear|SoftLimit", meta = (ClampMin = "0.0", ClampMax = "1.0"))
	float LinearRestitution = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Linear|SoftLimit", meta = (ClampMin = "0.0"))
	float LinearContactDistance = 0.0f;

	// --- Angular ---
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular")
	FLarmAngularAxisSettings Twist;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular")
	FLarmAngularAxisSettings Swing1;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular")
	FLarmAngularAxisSettings Swing2;

	/** Biases the symmetric (-Limit, +Limit) angular limits by this rotator (degrees). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular|Targets")
	FRotator AngularLimitOffset = FRotator::ZeroRotator;

	/** Target orientation (degrees) for angular position drives. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular|Targets")
	FRotator AngularOrientationTarget = FRotator::ZeroRotator;

	/** Target angular velocity (revolutions per second) for angular velocity drives. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular|Targets")
	FVector AngularVelocityTarget = FVector::ZeroVector;

	/** Force mode uses raw physical torque so heavier cargo naturally shifts suspension (default). Acceleration mode auto-scales by inertia. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular|Targets")
	ELarmDriveForceMode AngularForceMode = ELarmDriveForceMode::Force;

	/** Soft angular bump-stops when hitting Twist limit. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular|SoftLimit")
	bool bSoftTwistLimit = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular|SoftLimit", meta = (ClampMin = "0.0", EditCondition = "bSoftTwistLimit", EditConditionHides))
	float SoftTwistStiffness = 50.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular|SoftLimit", meta = (ClampMin = "0.0", EditCondition = "bSoftTwistLimit", EditConditionHides))
	float SoftTwistDamping = 5.0f;

	/** Soft angular bump-stops when hitting Swing1/Swing2 cone limits. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular|SoftLimit")
	bool bSoftSwingLimit = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular|SoftLimit", meta = (ClampMin = "0.0", EditCondition = "bSoftSwingLimit", EditConditionHides))
	float SoftSwingStiffness = 50.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Angular|SoftLimit", meta = (ClampMin = "0.0", EditCondition = "bSoftSwingLimit", EditConditionHides))
	float SoftSwingDamping = 5.0f;

	// --- Stability & Hidden Chaos Controls ---
	/** Disable collision between BodyA and BodyB. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stability")
	bool bDisableCollision = true;

	/** Stabilizes heavy chassis vs light wheels/bumpers inside the joint solve without changing world gravity. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stability")
	bool bEnableMassConditioning = true;

	/** Continuous inverse mass scale for BodyA (Parent) during the joint solve (0.0 = Parent immovable, 1.0 = full coupling). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stability", meta = (ClampMin = "0.0", ClampMax = "1.0"))
	float ParentInvMassScale = 1.0f;

	/** How much of BodyB's collision impulse transfers into BodyA (0.0 = none, 1.0 = normal). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stability", meta = (ClampMin = "0.0"))
	float ContactTransferScale = 0.0f;

	/** Linear joint solver is faster/SIMD-friendly; nonlinear is slower/more accurate. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stability")
	bool bUseLinearJointSolver = false;

	// --- Breakable ---
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Breakable")
	bool bLinearBreakable = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Breakable", meta = (ClampMin = "0.0", EditCondition = "bLinearBreakable", EditConditionHides))
	float LinearBreakThreshold = 50000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Breakable")
	bool bAngularBreakable = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Breakable", meta = (ClampMin = "0.0", EditCondition = "bAngularBreakable", EditConditionHides))
	float AngularBreakThreshold = 50000.0f;

	// --- Plasticity (Permanent Bending!) ---
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Plasticity")
	bool bLinearPlasticity = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Plasticity", meta = (ClampMin = "0.0", EditCondition = "bLinearPlasticity", EditConditionHides))
	float LinearPlasticityThreshold = 0.5f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Plasticity", meta = (EditCondition = "bLinearPlasticity", EditConditionHides))
	TEnumAsByte<EConstraintPlasticityType> LinearPlasticityType = CCPT_Free;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Plasticity")
	bool bAngularPlasticity = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Plasticity", meta = (ClampMin = "0.0", EditCondition = "bAngularPlasticity", EditConditionHides))
	float AngularPlasticityThreshold = 10.0f;

	// --- Violation Events (Bottom-Out / Overload Detection) ---
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Events", meta = (ClampMin = "0.0"))
	float LinearViolationThreshold = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Events", meta = (ClampMin = "0.0"))
	float AngularViolationThreshold = 0.0f;

	/** Outer shared radius sent to Chaos (max of all Limited linear axes). */
	float GetMaxLinearLimit() const
	{
		float MaxL = 0.0f;
		if (LinearX.bLimited) MaxL = FMath::Max(MaxL, LinearX.Limit);
		if (LinearY.bLimited) MaxL = FMath::Max(MaxL, LinearY.Limit);
		if (LinearZ.bLimited) MaxL = FMath::Max(MaxL, LinearZ.Limit);
		return MaxL;
	}

	bool NeedsCustomCallback() const
	{
		const float MaxL = GetMaxLinearLimit();
		return LinearX.NeedsCustomCallback(MaxL)
			|| LinearY.NeedsCustomCallback(MaxL)
			|| LinearZ.NeedsCustomCallback(MaxL)
			|| Twist.NeedsCustomCallback()
			|| Swing1.NeedsCustomCallback()
			|| Swing2.NeedsCustomCallback();
	}
};

/** Named reusable profile (like a UE5 Collision Profile). */
USTRUCT(BlueprintType)
struct LARM_API FLarmConstraintProfile
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Profile")
	FName ProfileName = TEXT("Default");

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Profile")
	FLarmConstraintSettingsData Settings;
};
