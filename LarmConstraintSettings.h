// Copyright LARM. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Engine/DeveloperSettings.h"
#include "Physics/LarmConstraintTypes.h"
#include "LarmConstraintSettings.generated.h"

/**
 * Project-wide LARM Constraint Profiles (Project Settings -> Game -> LARM Constraints).
 * Works just like UE5 Collision Profiles: define named presets once, pick one from the
 * Profile dropdown on any LarmConstraint as a starting point, then tweak freely!
 */
UCLASS(Config = Game, DefaultConfig, meta = (DisplayName = "LARM Constraints"))
class LARM_API ULarmConstraintSettings : public UDeveloperSettings
{
	GENERATED_BODY()

public:
	ULarmConstraintSettings();

	/** Reusable constraint profiles editable in Project Settings. */
	UPROPERTY(Config, EditAnywhere, BlueprintReadOnly, Category = "Profiles", meta = (TitleProperty = "ProfileName"))
	TArray<FLarmConstraintProfile> Profiles;

	/** Returns all profile names (used by the Details panel dropdown). */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint")
	static TArray<FName> GetAllProfileNames();

	/** Copies the named profile's settings into OutSettings. Returns false if not found. */
	UFUNCTION(BlueprintCallable, Category = "LARM Constraint")
	static bool GetProfileSettings(FName ProfileName, FLarmConstraintSettingsData& OutSettings);
};
