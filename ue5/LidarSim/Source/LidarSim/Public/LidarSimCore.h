// LidarSimCore.h - plain C++ helpers shared by the sensor and the recorder:
//   * coordinate conversion between Unreal Engine and lidarsim
//   * the point record
//   * the registry that gives hit actors a class label and an instance id
//
// Unreal Engine: centimetres, X forward, Y RIGHT, Z up (left-handed).
// lidarsim:      metres,      x forward, y LEFT,  z up (right-handed).
// So a position converts as (X, -Y, Z) / 100, and yaw changes sign.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"

namespace LidarSim
{
    // Position in Unreal (cm) -> position in lidarsim (m).
    inline FVector3f ToLidarSimPosition(const FVector& UePos)
    {
        return FVector3f(static_cast<float>(UePos.X * 0.01), static_cast<float>(-UePos.Y * 0.01),
                         static_cast<float>(UePos.Z * 0.01));
    }

    // Direction in Unreal -> direction in lidarsim (no scaling).
    inline FVector3f ToLidarSimDirection(const FVector& UeDir)
    {
        return FVector3f(static_cast<float>(UeDir.X), static_cast<float>(-UeDir.Y), static_cast<float>(UeDir.Z));
    }

    // Pose in lidarsim conventions: R = Rz(yaw) * Ry(pitch) * Rx(roll), degrees, positive pitch = nose DOWN.
    struct FPose
    {
        FVector3f Position = FVector3f::ZeroVector;
        float YawDeg = 0.f;
        float PitchDeg = 0.f;
        float RollDeg = 0.f;
    };

    // Converts through the axis vectors rather than the Euler angles, so no sign convention can go wrong.
    inline FPose ToLidarSimPose(const FTransform& T)
    {
        const FVector3f F = ToLidarSimDirection(T.GetUnitAxis(EAxis::X));   // forward
        const FVector3f L = -ToLidarSimDirection(T.GetUnitAxis(EAxis::Y));  // Unreal +Y is right, lidarsim +y is left
        const FVector3f U = ToLidarSimDirection(T.GetUnitAxis(EAxis::Z));   // up
        FPose P;
        P.Position = ToLidarSimPosition(T.GetLocation());
        P.YawDeg = FMath::RadiansToDegrees(FMath::Atan2(F.Y, F.X));
        P.PitchDeg = FMath::RadiansToDegrees(-FMath::Asin(FMath::Clamp(F.Z, -1.f, 1.f)));
        P.RollDeg = FMath::RadiansToDegrees(FMath::Atan2(L.Z, U.Z));
        return P;
    }

    // One lidar return, already in lidarsim conventions (this is what goes into the PLY file).
    struct FPoint
    {
        FVector3f World;     // metres, lidarsim world frame, includes range noise
        float Intensity = 0; // 0..1 (reflectivity x cos(incidence angle))
        uint8 Sensor = 0;
        uint8 Label = 0;     // class index (classes.csv)
        int32 Instance = -1; // object id (-1 = not an annotated object)
    };

    // Splitmix64, the same generator lidarsim uses, so noise and dropout are reproducible from a seed.
    struct FRng
    {
        uint64 S;
        explicit FRng(uint64 Seed) : S(Seed) {}
        uint64 Next()
        {
            uint64 Z = (S += 0x9E3779B97F4A7C15ULL);
            Z = (Z ^ (Z >> 30)) * 0xBF58476D1CE4E5B9ULL;
            Z = (Z ^ (Z >> 27)) * 0x94D049BB133111EBULL;
            return Z ^ (Z >> 31);
        }
        float Uniform() { return (Next() >> 40) * (1.0f / 16777216.0f); }
        float Gauss()
        {
            const float U1 = FMath::Max(Uniform(), 1e-7f), U2 = Uniform();
            return FMath::Sqrt(-2.0f * FMath::Loge(U1)) * FMath::Cos(2.0f * UE_PI * U2);
        }
    };

    inline uint64 MixSeed(uint64 A, uint64 B)
    {
        FRng R(A * 0x9E3779B97F4A7C15ULL ^ (B + 0x632BE59BD9B4E019ULL));
        return R.Next();
    }

    // Gives every hit actor a class label and (for annotated objects) a stable instance id.
    //
    // Actor tags used (Details panel -> Actor -> Tags):
    //   LidarSimObject   the actor is a ground-truth object: it gets an instance id and a row in gt_boxes.csv
    //   class:car        class name (default "object" for annotated objects, "static" for everything else)
    //   refl:0.6         reflectivity 0..1 used for the intensity (default: the sensor's DefaultReflectivity)
    //   name:truck_1     name written to gt_boxes.csv (default: the actor's label in the Outliner)
    //
    // Must be used from the game thread only.
    class FRegistry
    {
    public:
        FRegistry() { ClassNames.Add(TEXT("static")); }

        static bool IsObject(const AActor* A) { return A && A->ActorHasTag(TEXT("LidarSimObject")); }

        static FString TagValue(const AActor* A, const TCHAR* Prefix)
        {
            if (!A) return FString();
            const FString P(Prefix);
            for (const FName& Tag : A->Tags)
            {
                const FString S = Tag.ToString();
                if (S.StartsWith(P)) return S.RightChop(P.Len());
            }
            return FString();
        }

        static FString ClassOf(const AActor* A)
        {
            const FString C = TagValue(A, TEXT("class:"));
            if (!C.IsEmpty()) return C;
            return IsObject(A) ? FString(TEXT("object")) : FString(TEXT("static"));
        }

        static FString NameOf(const AActor* A)
        {
            const FString N = TagValue(A, TEXT("name:"));
            return N.IsEmpty() ? (A ? A->GetActorNameOrLabel() : FString(TEXT("none"))) : N;
        }

        // Reflectivity from the "refl:" tag, or Default.
        static float ReflectivityOf(const AActor* A, float Default)
        {
            const FString R = TagValue(A, TEXT("refl:"));
            return R.IsEmpty() ? Default : FMath::Clamp(FCString::Atof(*R), 0.f, 1.f);
        }

        uint8 LabelOf(const AActor* A)
        {
            const FString C = ClassOf(A);
            int32 Idx = ClassNames.IndexOfByKey(C);
            if (Idx == INDEX_NONE) Idx = ClassNames.Add(C);
            return static_cast<uint8>(FMath::Min(Idx, 255));
        }

        // Instance id of an annotated object (assigned on first use, 1, 2, 3, ...), -1 for anything else.
        int32 InstanceOf(const AActor* A)
        {
            if (!IsObject(A)) return -1;
            const TWeakObjectPtr<const AActor> Key(A);
            if (const int32* Found = Instances.Find(Key)) return *Found;
            const int32 Id = NextInstance++;
            Instances.Add(Key, Id);
            return Id;
        }

        const TArray<FString>& GetClassNames() const { return ClassNames; }

    private:
        TArray<FString> ClassNames;
        TMap<TWeakObjectPtr<const AActor>, int32> Instances;
        int32 NextInstance = 1;
    };
}
