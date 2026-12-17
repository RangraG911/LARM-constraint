// Copyright LARM. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Components/SceneComponent.h"
#include "PhysicsEngine/ConstraintInstance.h"
#include "Physics/LarmConstraintTypes.h"
#include "Chaos/SimCallbackObject.h"
#include "LarmConstraint.generated.h"

class UPrimitiveComponent;
struct FBodyInstance;

DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FLarmConstraintEventSignature, ULarmConstraint*, Constraint);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_ThreeParams(FLarmConstraintViolatedSignature, ULarmConstraint*, Constraint, float, LinearViolation, float, AngularViolation);

/** Lock-free 33-sample lookup table baked from FRuntimeFloatCurve on the Game Thread. */
struct FLarmCurveLUT
{
	static constexpr int32 NumSamples = 33;
	float Samples[NumSamples];
	bool bActive = false;

	FLarmCurveLUT()
	{
		for (int32 i = 0; i < NumSamples; ++i)
		{
			Samples[i] = 1.0f;
		}
	}

	float Eval(float NormalizedX) const
	{
		if (!bActive)
		{
			return 1.0f;
		}
		const float Clamped = FMath::Clamp(NormalizedX, 0.0f, 1.0f) * (NumSamples - 1);
		const int32 Idx0 = FMath::FloorToInt(Clamped);
		const int32 Idx1 = FMath::Min(Idx0 + 1, NumSamples - 1);
		const float Alpha = Clamped - static_cast<float>(Idx0);
		return FMath::Lerp(Samples[Idx0], Samples[Idx1], Alpha);
	}
};

struct FLarmAxisCallbackData
{
	bool bActive = false;
	bool bEnablePos = false;
	bool bEnableVel = false;
	bool bLimited = false;
	bool bEnforcePerAxisLimit = false;
	float Limit = 0.0f; // cm for linear, radians for angular
	float SoftLimitK = 0.0f;
	float SoftLimitC = 0.0f;
	float BaseK = 0.0f;
	float BaseC = 0.0f;
	float CompressionC = 0.0f;
	float ReboundC = 0.0f;
	float MaxForce = 0.0f;
	FLarmCurveLUT StiffnessLUT;
	FLarmCurveLUT DampingLUT;
};

struct FLarmConstraintSimInput : public Chaos::FSimCallbackInput
{
	bool bValid = false;
	bool bLinearAccelMode = true;
	bool bAngularAccelMode = true;
	Chaos::FUniqueIdx BodyAIdx;
	Chaos::FUniqueIdx BodyBIdx;
	FTransform LocalFrameA = FTransform::Identity;
	FTransform LocalFrameB = FTransform::Identity;
	FVector LinearTargetPos = FVector::ZeroVector;
	FVector LinearTargetVel = FVector::ZeroVector;
	FQuat AngularTargetRot = FQuat::Identity;
	FVector AngularTargetVel = FVector::ZeroVector; // rad/s
	FLarmAxisCallbackData LinearAxes[3];
	FLarmAxisCallbackData AngularAxes[3]; // 0=Twist(X), 1=Swing1(Y), 2=Swing2(Z)

	void Reset()
	{
		bValid = false;
	}
};

/**
 * Physics-thread callback registered ONLY when a ULarmConstraint uses inline stiffness/damping
 * curves or asymmetric compression/rebound damping. Applies only the delta over Chaos's native
 * XPBD joint drive so Chaos retains full solver stability!
 */
class FLarmConstraintSimCallback : public Chaos::TSimCallbackObject<
	FLarmConstraintSimInput,
	Chaos::FSimCallbackNoOutput,
	Chaos::ESimCallbackOptions::Presimulate>
{
public:
	virtual void OnPreSimulate_Internal() override;

private:
	FLarmConstraintSimInput CachedInput;
};

/** Editor-only helper primitive that keeps constraint lines visible even when unselected. */
UCLASS(Transient, NotPlaceable, Hidden)
class LARM_API ULarmConstraintDebugProxyComp : public UPrimitiveComponent
{
	GENERATED_BODY()

public:
	ULarmConstraintDebugProxyComp();

	TWeakObjectPtr<const class ULarmConstraint> OwnerConstraint;

#if WITH_EDITOR
	virtual FPrimitiveSceneProxy* CreateSceneProxy() override;
	virtual FBoxSphereBounds CalcBounds(const FTransform& LocalToWorld) const override;
#endif
};

/**
 * Custom hybrid physics constraint component for LARM.
 * Combines UE 5.7's native Chaos joint solver (rails, limits, mass conditioning, breakable,
 * plasticity) with an optional lock-free physics-thread callback for normalized inline K/C curves
 * and separate compression/rebound shock absorber damping.
 */
UCLASS(ClassGroup = (Physics), meta = (BlueprintSpawnableComponent, DisplayName = "Larm Constraint"),
	HideCategories = (Activation, "Components|Activation", Physics, Mobility))
class LARM_API ULarmConstraint : public USceneComponent
{
	GENERATED_BODY()

public:
	ULarmConstraint();

	// --- Profile Selection (Collision-Profile-style!) ---
	/** Pick a saved profile as a starting point, then freely tweak any knob below. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LARM Constraint|Profile", meta = (GetOptions = "GetAvailableProfileNames"))
	FName ProfileName = TEXT("Default");

	UFUNCTION()
	TArray<FName> GetAvailableProfileNames() const;

	UFUNCTION()
	TArray<FName> GetOwnerPrimitiveComponentNames() const;

	// --- Binding (Works inside BOTH Blueprint Editor & Level Editor — Zero Typing!) ---
	/** ParentAndGrandparent (default & zero-ambiguity!) or Manual dropdown / BindComponents() node. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LARM Constraint|Binding")
	ELarmConstraintBindMode BindMode = ELarmConstraintBindMode::ParentAndGrandparent;

	/** First rigid body (Parent / Frame / Chassis). Click dropdown to pick from this Blueprint's components! */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LARM Constraint|Binding", meta = (GetOptions = "GetOwnerPrimitiveComponentNames", DisplayName = "Body A (Parent)", EditCondition = "BindMode == ELarmConstraintBindMode::Manual", EditConditionHides))
	FName BodyAName = NAME_None;

	/** Second rigid body (Child / Wheel / Bumper / Sideboard). Click dropdown to pick from this Blueprint's components! */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LARM Constraint|Binding", meta = (GetOptions = "GetOwnerPrimitiveComponentNames", DisplayName = "Body B (Child)", EditCondition = "BindMode == ELarmConstraintBindMode::Manual", EditConditionHides))
	FName BodyBName = NAME_None;

	/** Optional bone name for BodyA (only needed if constraining a SkeletalMesh bone). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LARM Constraint|Binding|Advanced")
	FName BoneNameA = NAME_None;

	/** Optional bone name for BodyB (only needed if constraining a SkeletalMesh bone). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LARM Constraint|Binding|Advanced")
	FName BoneNameB = NAME_None;

	// --- Full 6-DOF Settings ---
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LARM Constraint|Settings", meta = (ShowOnlyInnerProperties))
	FLarmConstraintSettingsData Settings;

	// --- Editor Visualizer ---
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LARM Constraint|Visualizer")
	bool bShowVisualizer = true;

	/** Keep the 3D lines & angle arcs visible even when another component/actor is selected. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LARM Constraint|Visualizer")
	bool bAlwaysShowInEditor = true;

	/** Size (cm) of linear lines and angular cones in the editor viewport. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LARM Constraint|Visualizer", meta = (ClampMin = "5.0", ClampMax = "500.0"))
	float VisualizerSize = 45.0f;

	/** Line thickness for the editor viewport visualizer. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LARM Constraint|Visualizer", meta = (ClampMin = "1.0", ClampMax = "12.0"))
	float LineThickness = 3.0f;

	// --- Events ---
	UPROPERTY(BlueprintAssignable, Category = "LARM Constraint|Events")
	FLarmConstraintEventSignature OnConstraintBroken;

	UPROPERTY(BlueprintAssignable, Category = "LARM Constraint|Events")
	FLarmConstraintEventSignature OnPlasticDeformation;

	UPROPERTY(BlueprintAssignable, Category = "LARM Constraint|Events")
	FLarmConstraintViolatedSignature OnConstraintViolated;

	// --- Lifecycle ---
	virtual void InitializeComponent() override;
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
	virtual void OnRegister() override;
	virtual void OnUnregister() override;
#if WITH_EDITOR
	virtual void PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent) override;
	virtual void PostEditChangeChainProperty(FPropertyChangedChainEvent& PropertyChangedEvent) override;
#endif

	// --- Core Binding & Runtime API ---
	/** Bind two components directly at runtime (zero string typing!). */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint")
	void BindComponents(UPrimitiveComponent* InBodyA, UPrimitiveComponent* InBodyB, FName InBoneA = NAME_None, FName InBoneB = NAME_None);

	/** Loads a saved profile from Project Settings and applies it immediately. */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint")
	bool ApplyProfile(FName NewProfileName);

	/** Replaces all settings and pushes them to Chaos immediately. */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint")
	void SetSettings(const FLarmConstraintSettingsData& NewSettings);

	/** Pushes the current Settings struct to Chaos and updates/toggles the custom physics callback. */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint")
	void ApplySettings();

	/** Updates a single linear axis (X, Y, or Z) at runtime. */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint|Linear")
	void SetLinearAxisSettings(EAxis::Type Axis, const FLarmLinearAxisSettings& AxisSettings);

	/** Updates a single angular axis (X=Twist, Y=Swing1, Z=Swing2) at runtime. */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint|Angular")
	void SetAngularAxisSettings(EAxis::Type Axis, const FLarmAngularAxisSettings& AxisSettings);

	/** Updates a single linear axis's independent limit distance (cm). */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint|Linear")
	void SetLinearLimit(EAxis::Type Axis, float NewLimitCm);

	/** Sets the linear drive target position (cm) in the joint frame. */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint|Linear")
	void SetLinearTargetPosition(FVector TargetCm);

	/** Convenience setter to adjust ride height offset along the joint's Z axis (cm). */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint|Linear")
	void SetRideHeightOffset(float OffsetZCm);

	/** Sets the linear drive target velocity (cm/s) in the joint frame. */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint|Linear")
	void SetLinearTargetVelocity(FVector TargetVelocity);

	/** Sets the angular drive target orientation (degrees). */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint|Angular")
	void SetAngularTargetOrientation(FRotator TargetDegrees);

	/** Sets the angular drive target velocity (revolutions/sec). */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint|Angular")
	void SetAngularTargetVelocity(FVector TargetVelocityRevPerSec);

	/** Smoothly scales how much BodyB affects BodyA (0.0 = Parent immovable, 1.0 = full coupling). */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint|Stability")
	void SetParentInvMassScale(float Scale);

	/** Enables/disables Chaos mass conditioning for this joint. */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint|Stability")
	void SetMassConditioningEnabled(bool bEnabled);

	/** Configures breakable thresholds at runtime. */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint|Breakable")
	void SetBreakable(bool bLinear, float LinearThreshold, bool bAngular, float AngularThreshold);

	/** Configures plasticity (permanent bending) thresholds at runtime. */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint|Plasticity")
	void SetPlasticity(bool bLinear, float LinearThreshold, bool bAngular, float AngularThreshold);

	/** Configures violation callback thresholds for bottom-out SFX/VFX. */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint|Events")
	void SetViolationThresholds(float LinearCm, float AngularDegrees);

	/** Immediately snaps/breaks the constraint. */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint|Breakable")
	void BreakConstraint();

	// --- Live Blueprint Getters ---
	/** Returns the current displacement (cm) of BodyB's anchor relative to BodyA's anchor in BodyA's joint frame. */
	UFUNCTION(BlueprintPure, Category = "LARM Constraint|Telemetry")
	FVector GetLinearOffset() const;

	/** Returns normalized compression [0..1] along the specified axis (distance / LinearLimit). */
	UFUNCTION(BlueprintPure, Category = "LARM Constraint|Telemetry")
	float GetNormalizedCompression(EAxis::Type Axis = EAxis::Z) const;

	/** Returns current Twist angle (degrees). */
	UFUNCTION(BlueprintPure, Category = "LARM Constraint|Telemetry")
	float GetCurrentTwist() const { return ConstraintInstance.GetCurrentTwist(); }

	/** Returns current Swing1 angle (degrees). */
	UFUNCTION(BlueprintPure, Category = "LARM Constraint|Telemetry")
	float GetCurrentSwing1() const { return ConstraintInstance.GetCurrentSwing1(); }

	/** Returns current Swing2 angle (degrees). */
	UFUNCTION(BlueprintPure, Category = "LARM Constraint|Telemetry")
	float GetCurrentSwing2() const { return ConstraintInstance.GetCurrentSwing2(); }

	/** Returns the constraint force and torque applied on the last physics step. */
	UFUNCTION(BlueprintPure, Category = "LARM Constraint|Telemetry")
	void GetConstraintForce(FVector& OutLinearForce, FVector& OutAngularForce) const;

	/** Returns true if the constraint has been broken. */
	UFUNCTION(BlueprintPure, Category = "LARM Constraint|Telemetry")
	bool IsBroken() const { return bIsBroken; }

	/** Resolves BodyA / BodyB primitive components (also used by Editor Visualizer). */
	UPrimitiveComponent* ResolveBodyA() const;
	UPrimitiveComponent* ResolveBodyB() const;

	/** Direct access to underlying FConstraintInstance. */
	const FConstraintInstance& GetConstraintInstance() const { return ConstraintInstance; }

protected:
	void InitConstraint();
	void TermConstraint();
	void PushSettingsToChaos();
	void UpdateCustomCallbackRegistration();
	void PushCallbackInput();
	void UnregisterCustomCallback();
	void UpdateReferenceFrames();

	void HandleConstraintBroken(int32 ConstraintIndex);
	void HandlePlasticDeformation(int32 ConstraintIndex);
	void HandleConstraintViolated(int32 ConstraintIndex, float LinearViolation, float AngularViolation);

	mutable FConstraintInstance ConstraintInstance;

	TWeakObjectPtr<UPrimitiveComponent> OverrideBodyA;
	TWeakObjectPtr<UPrimitiveComponent> OverrideBodyB;

	/** Captured in InitializeComponent() BEFORE UE5 auto-detaches simulating physics bodies at BeginPlay! */
	TWeakObjectPtr<UPrimitiveComponent> CachedParentBody;
	TWeakObjectPtr<UPrimitiveComponent> CachedGrandparentBody;

	FLarmConstraintSimCallback* SimCallback = nullptr;
	bool bIsBroken = false;
	bool bIsInitialized = false;

#if WITH_EDITORONLY_DATA
	/** Lightweight editor-only primitive component so 3D lines stay visible even when unselected. */
	UPROPERTY(Transient)
	TObjectPtr<class UPrimitiveComponent> AlwaysVisibleDebugComp;
#endif
};
