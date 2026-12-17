// Copyright LARM. All Rights Reserved.

#include "Physics/LarmConstraintSettings.h"

ULarmConstraintSettings::ULarmConstraintSettings()
{
	CategoryName = TEXT("Game");
	SectionName = TEXT("LARM Constraints");

	// Seed ready-to-use truck profiles out of the box!
	{
		FLarmConstraintProfile DefaultProf;
		DefaultProf.ProfileName = TEXT("Default");
		Profiles.Add(DefaultProf);
	}
	{
		FLarmConstraintProfile FrontStrut;
		FrontStrut.ProfileName = TEXT("FrontStrut");
		FrontStrut.Settings.LinearX.SetMotion(LCM_Locked);
		FrontStrut.Settings.LinearY.SetMotion(LCM_Locked);
		FrontStrut.Settings.LinearZ.SetMotion(LCM_Limited);
		FrontStrut.Settings.LinearZ.Limit = 30.0f;
		FrontStrut.Settings.LinearZ.bEnablePositionDrive = true;
		FrontStrut.Settings.LinearZ.Stiffness = 40.0f;
		FrontStrut.Settings.LinearZ.CompressionDamping = 0.7f;
		FrontStrut.Settings.LinearZ.ReboundDamping = 1.1f;
		FrontStrut.Settings.bSoftLinearLimit = true;
		FrontStrut.Settings.SoftLinearStiffness = 120.0f;
		FrontStrut.Settings.SoftLinearDamping = 15.0f;
		Profiles.Add(FrontStrut);
	}
	{
		FLarmConstraintProfile TrailingArm;
		TrailingArm.ProfileName = TEXT("TrailingArm");
		TrailingArm.Settings.LinearX.SetMotion(LCM_Locked);
		TrailingArm.Settings.LinearY.SetMotion(LCM_Locked);
		TrailingArm.Settings.LinearZ.SetMotion(LCM_Locked);
		TrailingArm.Settings.Twist.SetMotion(ACM_Limited);
		TrailingArm.Settings.Twist.LimitDegrees = 35.0f;
		TrailingArm.Settings.Twist.bEnablePositionDrive = true;
		TrailingArm.Settings.Twist.Stiffness = 50.0f;
		TrailingArm.Settings.Twist.CompressionDamping = 0.7f;
		TrailingArm.Settings.Twist.ReboundDamping = 1.1f;
		TrailingArm.Settings.bSoftTwistLimit = true;
		Profiles.Add(TrailingArm);
	}
	{
		FLarmConstraintProfile BreakableBumper;
		BreakableBumper.ProfileName = TEXT("BreakableBumper");
		BreakableBumper.Settings.bLinearBreakable = true;
		BreakableBumper.Settings.LinearBreakThreshold = 65000.0f;
		BreakableBumper.Settings.bAngularBreakable = true;
		BreakableBumper.Settings.AngularBreakThreshold = 80000.0f;
		BreakableBumper.Settings.bAngularPlasticity = true;
		BreakableBumper.Settings.AngularPlasticityThreshold = 12.0f;
		Profiles.Add(BreakableBumper);
	}
	{
		FLarmConstraintProfile SwingingSideboard;
		SwingingSideboard.ProfileName = TEXT("SwingingSideboard");
		SwingingSideboard.Settings.Twist.SetMotion(ACM_Limited);
		SwingingSideboard.Settings.Twist.LimitDegrees = 90.0f;
		SwingingSideboard.Settings.Twist.bEnablePositionDrive = true;
		SwingingSideboard.Settings.Twist.Stiffness = 10.0f;
		SwingingSideboard.Settings.Twist.CompressionDamping = 0.6f;
		SwingingSideboard.Settings.Twist.ReboundDamping = 0.6f;
		SwingingSideboard.Settings.bLinearBreakable = true;
		SwingingSideboard.Settings.LinearBreakThreshold = 40000.0f;
		Profiles.Add(SwingingSideboard);
	}
	{
		FLarmConstraintProfile CabMount;
		CabMount.ProfileName = TEXT("CabMount");
		CabMount.Settings.LinearX.SetMotion(LCM_Limited);
		CabMount.Settings.LinearX.Limit = 4.0f;
		CabMount.Settings.LinearY.SetMotion(LCM_Limited);
		CabMount.Settings.LinearY.Limit = 4.0f;
		CabMount.Settings.LinearZ.SetMotion(LCM_Limited);
		CabMount.Settings.LinearZ.Limit = 8.0f;
		CabMount.Settings.LinearZ.bEnablePositionDrive = true;
		CabMount.Settings.LinearZ.Stiffness = 25.0f;
		CabMount.Settings.LinearZ.CompressionDamping = 0.8f;
		CabMount.Settings.LinearZ.ReboundDamping = 1.1f;
		CabMount.Settings.Swing1.SetMotion(ACM_Limited);
		CabMount.Settings.Swing1.LimitDegrees = 8.0f;
		CabMount.Settings.Swing2.SetMotion(ACM_Limited);
		CabMount.Settings.Swing2.LimitDegrees = 8.0f;
		Profiles.Add(CabMount);
	}
}

TArray<FName> ULarmConstraintSettings::GetAllProfileNames()
{
	TArray<FName> Names;
	if (const ULarmConstraintSettings* Settings = GetDefault<ULarmConstraintSettings>())
	{
		for (const FLarmConstraintProfile& Profile : Settings->Profiles)
		{
			if (!Profile.ProfileName.IsNone())
			{
				Names.AddUnique(Profile.ProfileName);
			}
		}
	}
	if (Names.Num() == 0)
	{
		Names.Add(TEXT("Default"));
	}
	return Names;
}

bool ULarmConstraintSettings::GetProfileSettings(FName ProfileName, FLarmConstraintSettingsData& OutSettings)
{
	if (const ULarmConstraintSettings* Settings = GetDefault<ULarmConstraintSettings>())
	{
		for (const FLarmConstraintProfile& Profile : Settings->Profiles)
		{
			if (Profile.ProfileName == ProfileName)
			{
				OutSettings = Profile.Settings;
				return true;
			}
		}
	}
	return false;
}
