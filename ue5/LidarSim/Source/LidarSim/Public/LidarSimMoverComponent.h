// LidarSimMoverComponent.h - moves its actor straight ahead at a constant speed. Enough to build test
// scenarios (cars, cyclists, pedestrians) from simple meshes without vehicle physics or AI.
#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"

#include "LidarSimMoverComponent.generated.h"

UCLASS(ClassGroup = (LidarSim), meta = (BlueprintSpawnableComponent))
class LIDARSIM_API ULidarSimMoverComponent : public UActorComponent
{
    GENERATED_BODY()

public:
    ULidarSimMoverComponent();

    /** Speed along the actor's forward (red X) arrow, metres per second. Negative = backwards. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim", meta = (Units = "m/s"))
    float SpeedMps = 8.f;

    /** Seconds to wait before starting to move (e.g. a pedestrian stepping out later). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim", meta = (ClampMin = "0.0", Units = "s"))
    float StartDelaySeconds = 0.f;

    /** Stop after this distance in metres (0 = never stop). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim", meta = (ClampMin = "0.0", Units = "m"))
    float StopAfterMeters = 0.f;

    virtual void BeginPlay() override;
    virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

private:
    float Elapsed = 0.f;
    float Travelled = 0.f;
};
