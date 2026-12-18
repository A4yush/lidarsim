// LidarSimMoverComponent.cpp
#include "LidarSimMoverComponent.h"

#include "GameFramework/Actor.h"

ULidarSimMoverComponent::ULidarSimMoverComponent()
{
    PrimaryComponentTick.bCanEverTick = true;
    PrimaryComponentTick.TickGroup = TG_PrePhysics;  // move before the recorder scans (TG_PostUpdateWork)
}

void ULidarSimMoverComponent::BeginPlay()
{
    Super::BeginPlay();
    Elapsed = 0.f;
    Travelled = 0.f;
}

void ULidarSimMoverComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
    Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
    AActor* Owner = GetOwner();
    if (!Owner) return;
    Elapsed += DeltaTime;
    if (Elapsed < StartDelaySeconds) return;
    float Step = SpeedMps * DeltaTime;  // metres
    if (StopAfterMeters > 0.f)
    {
        const float Left = StopAfterMeters - Travelled;
        if (Left <= 0.f) return;
        Step = FMath::Sign(Step) * FMath::Min(FMath::Abs(Step), Left);
    }
    Travelled += FMath::Abs(Step);
    // The root must be Movable (Details panel -> Transform -> Mobility).
    Owner->AddActorWorldOffset(Owner->GetActorForwardVector() * (Step * 100.0), /*bSweep=*/false);
}
