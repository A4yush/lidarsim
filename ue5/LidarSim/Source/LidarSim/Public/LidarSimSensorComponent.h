// LidarSimSensorComponent.h - a spinning multi-beam lidar you attach to any actor (car, pole, drone).
//
// The sensor uses the same model as lidarsim: channels at fixed elevations, AzimuthSteps firings per
// revolution, Gaussian range noise, random dropout, intensity = reflectivity x cos(incidence angle).
// One call to Scan() fires all rays at once (no motion distortion inside a sweep).
#pragma once

#include "CoreMinimal.h"
#include "Components/SceneComponent.h"
#include "Engine/EngineTypes.h"
#include "LidarSimCore.h"

#include "LidarSimSensorComponent.generated.h"

UENUM(BlueprintType)
enum class ELidarSimPreset : uint8
{
    VLP16 UMETA(DisplayName = "Velodyne VLP-16 (16 ch, -15..+15 deg)"),
    HDL32E UMETA(DisplayName = "Velodyne HDL-32E (32 ch, -30.67..+10.67 deg)"),
    HDL64E UMETA(DisplayName = "Velodyne HDL-64E (64 ch, -24.9..+2 deg)"),
    Custom UMETA(DisplayName = "Custom (use the values below)")
};

UCLASS(ClassGroup = (LidarSim), meta = (BlueprintSpawnableComponent),
       HideCategories = (Mobility, LOD, Cooking, Physics, Collision))
class LIDARSIM_API ULidarSimSensorComponent : public USceneComponent
{
    GENERATED_BODY()

public:
    ULidarSimSensorComponent();

    // ---- identity
    /** Name used in the file names (frame_0000_<SensorName>.ply). Letters, digits and _ only. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim|Identity")
    FString SensorName = TEXT("ego");

    /** 0 = the ego car (the receiver). Senders use 1, 2, 3, ... without gaps. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim|Identity", meta = (ClampMin = "0", ClampMax = "254"))
    int32 SensorId = 0;

    // ---- sensor model
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim|Model")
    ELidarSimPreset Preset = ELidarSimPreset::VLP16;

    /** Custom preset only: number of beams, spread evenly between LowerFovDeg and UpperFovDeg. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim|Model", meta = (ClampMin = "1", ClampMax = "256", EditCondition = "Preset == ELidarSimPreset::Custom"))
    int32 Channels = 16;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim|Model", meta = (EditCondition = "Preset == ELidarSimPreset::Custom"))
    float LowerFovDeg = -15.f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim|Model", meta = (EditCondition = "Preset == ELidarSimPreset::Custom"))
    float UpperFovDeg = 15.f;

    /** Firings per revolution (horizontal resolution = 360 / AzimuthSteps). Custom preset only. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim|Model", meta = (ClampMin = "16", ClampMax = "8192", EditCondition = "Preset == ELidarSimPreset::Custom"))
    int32 AzimuthSteps = 1800;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim|Model", meta = (ClampMin = "0.0", Units = "m"))
    float MinRangeM = 0.5f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim|Model", meta = (ClampMin = "1.0", Units = "m"))
    float MaxRangeM = 100.f;

    /** Gaussian range noise, 1 sigma, metres. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim|Model", meta = (ClampMin = "0.0"))
    float RangeNoiseSigmaM = 0.03f;

    /** Probability that a valid return is lost. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim|Model", meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float Dropout = 0.01f;

    /** Reflectivity of surfaces without a "refl:" tag. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim|Model", meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float DefaultReflectivity = 0.5f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim|Model")
    int32 Seed = 1;

    // ---- tracing
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim|Tracing")
    TEnumAsByte<ECollisionChannel> TraceChannel = ECC_Visibility;

    /** Trace against the real triangles (true) instead of simplified collision (false). Needed for accurate shapes. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim|Tracing")
    bool bTraceComplex = true;

    /** Spread the rays over all CPU cores. Turn off if you ever see a crash inside a scan. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim|Tracing")
    bool bParallelTraces = true;

    // ---- debug view
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim|Debug")
    bool bDrawDebugPoints = false;

    /** Draw every Nth point only (drawing is slow). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim|Debug", meta = (ClampMin = "1"))
    int32 DebugPointEvery = 4;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim|Debug", meta = (ClampMin = "0.5"))
    float DebugPointSize = 3.f;

    // ---- API
    /** Fires one full revolution. Frame is only used to seed the noise. Returns the number of points. */
    UFUNCTION(BlueprintCallable, Category = "LidarSim")
    int32 ScanNow(int32 Frame);

    /** Same as ScanNow, but labels hits through a shared registry (used by the recorder). */
    int32 Scan(int32 Frame, LidarSim::FRegistry& Registry);

    UFUNCTION(BlueprintPure, Category = "LidarSim")
    int32 GetLastPointCount() const { return LastScan.Num(); }

    UFUNCTION(BlueprintPure, Category = "LidarSim")
    int32 GetRaysPerScan() const;

    /** Elevation of every beam in degrees (+ = up), resolved from the preset. */
    UFUNCTION(BlueprintPure, Category = "LidarSim")
    TArray<float> GetElevationsDeg() const;

    int32 GetEffectiveAzimuthSteps() const;

    const TArray<LidarSim::FPoint>& GetLastScan() const { return LastScan; }

private:
    TArray<LidarSim::FPoint> LastScan;
    LidarSim::FRegistry OwnRegistry;  // used by ScanNow when no recorder is involved
};
