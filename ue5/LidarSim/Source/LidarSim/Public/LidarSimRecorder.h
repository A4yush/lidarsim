// LidarSimRecorder.h - place ONE of these in a level. While the game runs it scans every LidarSim sensor
// each frame and writes a lidarsim dataset folder:
//
//   dataset.txt, poses.csv, gt_boxes.csv, classes.csv, frame_NNNN_<sensor>.ply
//
// which "lidarsim --input <folder>" evaluates (early / late fusion, link model, sweeps).
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "LidarSimCore.h"

#include "LidarSimRecorder.generated.h"

class ULidarSimSensorComponent;

UCLASS(ClassGroup = (LidarSim))
class LIDARSIM_API ALidarSimRecorder : public AActor
{
    GENERATED_BODY()

public:
    ALidarSimRecorder();

    /** Absolute folder. Empty = <Project>/Saved/LidarSim/<date_time>. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim")
    FString OutputFolder;

    /** Frames per second written to the dataset (= lidar rotation rate). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim", meta = (ClampMin = "1.0", ClampMax = "50.0"))
    float FrameRateHz = 10.f;

    /** Run the game with a fixed time step of 1/FrameRateHz while recording: one recorded frame per game
        frame, and the result does not depend on how fast your PC is. Strongly recommended. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim")
    bool bFixedTimeStep = true;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim")
    bool bRecordOnBeginPlay = true;

    /** Frames skipped at the start so physics and traffic can settle. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim", meta = (ClampMin = "0"))
    int32 WarmupFrames = 5;

    /** Stop after this many frames (0 = until the game stops). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim", meta = (ClampMin = "0"))
    int32 MaxFrames = 200;

    /** Sensors to record. Leave empty to use every LidarSim sensor in the level. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "LidarSim")
    TArray<TObjectPtr<ULidarSimSensorComponent>> Sensors;

    UFUNCTION(BlueprintCallable, Category = "LidarSim")
    bool StartRecording();

    UFUNCTION(BlueprintCallable, Category = "LidarSim")
    void StopRecording();

    UFUNCTION(BlueprintPure, Category = "LidarSim")
    bool IsRecording() const { return bRecording; }

    UFUNCTION(BlueprintPure, Category = "LidarSim")
    int32 GetFramesRecorded() const { return FramesRecorded; }

    UFUNCTION(BlueprintPure, Category = "LidarSim")
    FString GetDatasetFolder() const { return Folder; }

    virtual void Tick(float DeltaSeconds) override;

protected:
    virtual void BeginPlay() override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;

private:
    void RecordFrame();
    void WriteClasses() const;
    bool WritePly(const FString& Path, const TArray<LidarSim::FPoint>& Points) const;
    void AppendText(const FString& File, const FString& Text) const;

    LidarSim::FRegistry Registry;
    TArray<ULidarSimSensorComponent*> Active;  // sorted by SensorId
    FString Folder;
    bool bRecording = false;
    int32 FramesRecorded = 0;
    int32 WarmupLeft = 0;
    double Accumulator = 0.0;
    int32 EgoInstance = -1;

    bool bSavedFixedStep = false;
    double SavedFixedDelta = 0.0;
};
