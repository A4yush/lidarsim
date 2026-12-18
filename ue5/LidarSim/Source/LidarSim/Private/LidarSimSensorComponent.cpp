// LidarSimSensorComponent.cpp - ray casting with Unreal Engine line traces
#include "LidarSimSensorComponent.h"

#include "Async/ParallelFor.h"
#include "CollisionQueryParams.h"
#include "DrawDebugHelpers.h"
#include "Engine/World.h"

ULidarSimSensorComponent::ULidarSimSensorComponent()
{
    PrimaryComponentTick.bCanEverTick = false;  // scans are triggered by the recorder or by Blueprint
}

TArray<float> ULidarSimSensorComponent::GetElevationsDeg() const
{
    float Lo = LowerFovDeg, Hi = UpperFovDeg;
    int32 N = Channels;
    switch (Preset)
    {
        case ELidarSimPreset::VLP16: Lo = -15.f; Hi = 15.f; N = 16; break;
        case ELidarSimPreset::HDL32E: Lo = -30.67f; Hi = 10.67f; N = 32; break;
        case ELidarSimPreset::HDL64E: Lo = -24.9f; Hi = 2.f; N = 64; break;
        default: break;
    }
    N = FMath::Max(N, 1);
    TArray<float> E;
    E.SetNum(N);
    for (int32 I = 0; I < N; ++I) E[I] = N == 1 ? Lo : Lo + (Hi - Lo) * I / (N - 1);  // same as lidarsim
    return E;
}

int32 ULidarSimSensorComponent::GetEffectiveAzimuthSteps() const
{
    switch (Preset)
    {
        case ELidarSimPreset::VLP16:
        case ELidarSimPreset::HDL32E: return 1800;
        case ELidarSimPreset::HDL64E: return 2000;
        default: return FMath::Max(AzimuthSteps, 16);
    }
}

int32 ULidarSimSensorComponent::GetRaysPerScan() const
{
    return GetElevationsDeg().Num() * GetEffectiveAzimuthSteps();
}

int32 ULidarSimSensorComponent::ScanNow(int32 Frame)
{
    return Scan(Frame, OwnRegistry);
}

int32 ULidarSimSensorComponent::Scan(int32 Frame, LidarSim::FRegistry& Registry)
{
    LastScan.Reset();
    UWorld* World = GetWorld();
    if (!World) return 0;

    const TArray<float> Elev = GetElevationsDeg();
    const int32 NCh = Elev.Num();
    const int32 NAz = GetEffectiveAzimuthSteps();
    TArray<float> SinE, CosE;
    SinE.SetNum(NCh);
    CosE.SetNum(NCh);
    for (int32 C = 0; C < NCh; ++C)
    {
        SinE[C] = FMath::Sin(FMath::DegreesToRadians(Elev[C]));
        CosE[C] = FMath::Cos(FMath::DegreesToRadians(Elev[C]));
    }

    const FTransform T = GetComponentTransform();
    const FVector Origin = T.GetLocation();
    const FQuat Q = T.GetRotation();
    const double MaxRangeCm = MaxRangeM * 100.0;

    // The actor carrying the sensor (car body, pole) does not block its own beams.
    FCollisionQueryParams Params(SCENE_QUERY_STAT(LidarSimScan), bTraceComplex, GetOwner());
    Params.bReturnPhysicalMaterial = false;

    // One slot per ray, filled in parallel; compacted afterwards in a fixed order (azimuth, then channel),
    // so the output is the same no matter how the work was split across threads.
    struct FRay
    {
        bool bValid;
        FVector HitUe;           // where the measured point is, Unreal coordinates (for debug drawing)
        FVector3f WorldLs;       // same point, lidarsim coordinates
        float CosInc;
        const AActor* Actor;
    };
    TArray<FRay> Rays;
    Rays.SetNumZeroed(NCh * NAz);

    const uint64 SeedBase = LidarSim::MixSeed(static_cast<uint64>(Seed),
                                              static_cast<uint64>(Frame) * 256 + static_cast<uint64>(SensorId));
    const ECollisionChannel Channel = TraceChannel.GetValue();
    const float MinR = MinRangeM, MaxR = MaxRangeM, Sigma = RangeNoiseSigmaM, Drop = Dropout;

    auto Fire = [&](int32 A)
    {
        LidarSim::FRng Rng(LidarSim::MixSeed(SeedBase, static_cast<uint64>(A)));
        const float Az = 2.f * UE_PI * A / NAz;  // counter-clockwise seen from above, like lidarsim
        const float Ca = FMath::Cos(Az), Sa = FMath::Sin(Az);
        for (int32 C = 0; C < NCh; ++C)
        {
            // Beam direction in the sensor frame, lidarsim convention (y left) converted to Unreal (y right).
            const FVector DirLocalUe(CosE[C] * Ca, -CosE[C] * Sa, SinE[C]);
            const FVector Dir = Q.RotateVector(DirLocalUe);
            FHitResult Hit;
            if (!World->LineTraceSingleByChannel(Hit, Origin, Origin + Dir * MaxRangeCm, Channel, Params)) continue;
            const float Range = static_cast<float>(Hit.Distance * 0.01) + Sigma * Rng.Gauss();
            if (Range < MinR || Range > MaxR) continue;
            if (Rng.Uniform() < Drop) continue;
            FRay& R = Rays[A * NCh + C];
            R.bValid = true;
            R.HitUe = Origin + Dir * (Range * 100.0);
            R.WorldLs = LidarSim::ToLidarSimPosition(R.HitUe);
            R.CosInc = FMath::Max(0.f, static_cast<float>(-FVector::DotProduct(Hit.ImpactNormal, Dir)));
            R.Actor = Hit.GetActor();
        }
    };

    if (bParallelTraces) ParallelFor(NAz, Fire);
    else for (int32 A = 0; A < NAz; ++A) Fire(A);

    // Labels, instance ids and intensities are resolved on the game thread (the registry is not thread-safe).
    LastScan.Reserve(Rays.Num() / 2);
    TMap<const AActor*, TTuple<uint8, int32, float>> Cache;
    int32 Drawn = 0;
    for (const FRay& R : Rays)
    {
        if (!R.bValid) continue;
        TTuple<uint8, int32, float>* Info = Cache.Find(R.Actor);
        if (!Info)
        {
            Info = &Cache.Add(R.Actor, MakeTuple(Registry.LabelOf(R.Actor), Registry.InstanceOf(R.Actor),
                                                 LidarSim::FRegistry::ReflectivityOf(R.Actor, DefaultReflectivity)));
        }
        LidarSim::FPoint P;
        P.World = R.WorldLs;
        P.Intensity = FMath::Min(1.f, Info->Get<2>() * R.CosInc);
        P.Sensor = static_cast<uint8>(SensorId);
        P.Label = Info->Get<0>();
        P.Instance = Info->Get<1>();
        LastScan.Add(P);

        if (bDrawDebugPoints && (Drawn++ % FMath::Max(DebugPointEvery, 1)) == 0)
        {
            const FColor Col = P.Instance >= 0 ? FColor::Red : FColor::MakeRedToGreenColorFromScalar(P.Intensity);
            DrawDebugPoint(World, R.HitUe, DebugPointSize, Col, false, 0.15f);
        }
    }
    return LastScan.Num();
}
