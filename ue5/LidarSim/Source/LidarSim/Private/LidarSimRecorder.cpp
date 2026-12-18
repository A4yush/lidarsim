// LidarSimRecorder.cpp - frame loop and file writing
#include "LidarSimRecorder.h"

#include "EngineUtils.h"
#include "HAL/FileManager.h"
#include "LidarSimSensorComponent.h"
#include "Misc/App.h"
#include "Misc/DateTime.h"
#include "Misc/EngineVersion.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

DEFINE_LOG_CATEGORY_STATIC(LogLidarSim, Log, All);

ALidarSimRecorder::ALidarSimRecorder()
{
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.TickGroup = TG_PostUpdateWork;  // after physics and animation: poses are final
}

void ALidarSimRecorder::BeginPlay()
{
    Super::BeginPlay();
    if (bRecordOnBeginPlay) StartRecording();
}

void ALidarSimRecorder::EndPlay(const EEndPlayReason::Type Reason)
{
    StopRecording();
    Super::EndPlay(Reason);
}

bool ALidarSimRecorder::StartRecording()
{
    if (bRecording) return true;
    UWorld* World = GetWorld();
    if (!World) return false;

    // ---- collect the sensors
    Active.Reset();
    for (ULidarSimSensorComponent* S : Sensors)
        if (S) Active.Add(S);
    if (Active.Num() == 0)
    {
        for (TActorIterator<AActor> It(World); It; ++It)
        {
            TArray<ULidarSimSensorComponent*> Found;
            It->GetComponents(Found);
            Active.Append(Found);
        }
    }
    Active.Sort([](const ULidarSimSensorComponent& A, const ULidarSimSensorComponent& B) { return A.SensorId < B.SensorId; });
    for (int32 I = 0; I < Active.Num(); ++I)
    {
        if (Active[I]->SensorId != I)
        {
            UE_LOG(LogLidarSim, Error,
                   TEXT("LidarSim: sensor ids must be 0, 1, 2, ... without gaps or duplicates (found id %d at position %d, sensor '%s'). Recording not started."),
                   Active[I]->SensorId, I, *Active[I]->SensorName);
            return false;
        }
    }
    if (Active.Num() == 0)
    {
        UE_LOG(LogLidarSim, Error, TEXT("LidarSim: no LidarSim sensor in the level. Recording not started."));
        return false;
    }

    // ---- output folder
    Folder = OutputFolder.IsEmpty()
                 ? FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("LidarSim"), FDateTime::Now().ToString(TEXT("%Y%m%d_%H%M%S")))
                 : OutputFolder;
    Folder = FPaths::ConvertRelativePathToFull(Folder);
    if (!IFileManager::Get().MakeDirectory(*Folder, /*Tree=*/true))
    {
        UE_LOG(LogLidarSim, Error, TEXT("LidarSim: cannot create folder %s"), *Folder);
        return false;
    }

    // ---- give every annotated object its id now, so ids do not depend on which sensor sees it first
    Registry = LidarSim::FRegistry();
    for (TActorIterator<AActor> It(World); It; ++It)
    {
        if (LidarSim::FRegistry::IsObject(*It))
        {
            Registry.InstanceOf(*It);
            Registry.LabelOf(*It);
        }
    }
    EgoInstance = Registry.InstanceOf(Active[0]->GetOwner());  // -1 if the ego car is not tagged

    // ---- header files
    const FString Meta = FString::Printf(
        TEXT("format lidarsim-dataset\nversion 1\nsource unreal %s LidarSim plugin 0.4.0, level %s\nrate_hz %.3f\ncoordinates world\nego_instance %d\n"),
        *FEngineVersion::Current().ToString(), *World->GetMapName(), FrameRateHz, EgoInstance);
    FFileHelper::SaveStringToFile(Meta, *FPaths::Combine(Folder, TEXT("dataset.txt")));
    FFileHelper::SaveStringToFile(TEXT("frame,sensor_id,name,x,y,z,yaw_deg,pitch_deg,roll_deg\n"),
                                  *FPaths::Combine(Folder, TEXT("poses.csv")));
    FFileHelper::SaveStringToFile(TEXT("frame,instance,name,class,cx,cy,cz,length,width,height,yaw_deg\n"),
                                  *FPaths::Combine(Folder, TEXT("gt_boxes.csv")));
    WriteClasses();

    // ---- fixed time step: every game frame advances the simulation by exactly 1/FrameRateHz
    bSavedFixedStep = FApp::UseFixedTimeStep();
    SavedFixedDelta = FApp::GetFixedDeltaTime();
    if (bFixedTimeStep)
    {
        FApp::SetUseFixedTimeStep(true);
        FApp::SetFixedDeltaTime(1.0 / FrameRateHz);
    }

    FramesRecorded = 0;
    WarmupLeft = WarmupFrames;
    Accumulator = 0.0;
    bRecording = true;
    UE_LOG(LogLidarSim, Log, TEXT("LidarSim: recording %d sensors to %s"), Active.Num(), *Folder);
    return true;
}

void ALidarSimRecorder::StopRecording()
{
    if (!bRecording) return;
    bRecording = false;
    if (bFixedTimeStep)
    {
        FApp::SetUseFixedTimeStep(bSavedFixedStep);
        FApp::SetFixedDeltaTime(SavedFixedDelta);
    }
    WriteClasses();
    UE_LOG(LogLidarSim, Log, TEXT("LidarSim: recorded %d frames to %s"), FramesRecorded, *Folder);
}

void ALidarSimRecorder::Tick(float DeltaSeconds)
{
    Super::Tick(DeltaSeconds);
    if (!bRecording) return;
    if (WarmupLeft > 0)
    {
        --WarmupLeft;
        return;
    }
    if (!bFixedTimeStep)
    {
        // Variable frame rate: record whenever 1/FrameRateHz of game time has passed.
        Accumulator += DeltaSeconds;
        if (FramesRecorded > 0 && Accumulator < 1.0 / FrameRateHz) return;
        Accumulator = FMath::Fmod(Accumulator, 1.0 / FrameRateHz);
    }
    RecordFrame();
    if (MaxFrames > 0 && FramesRecorded >= MaxFrames) StopRecording();
}

void ALidarSimRecorder::RecordFrame()
{
    const int32 F = FramesRecorded;
    FString Poses, Boxes;

    for (ULidarSimSensorComponent* S : Active)
    {
        if (!IsValid(S)) continue;
        S->Scan(F, Registry);
        const FString File = FString::Printf(TEXT("frame_%04d_%s.ply"), F, *S->SensorName);
        WritePly(FPaths::Combine(Folder, File), S->GetLastScan());
        const LidarSim::FPose P = LidarSim::ToLidarSimPose(S->GetComponentTransform());
        Poses += FString::Printf(TEXT("%d,%d,%s,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f\n"), F, S->SensorId, *S->SensorName,
                                 P.Position.X, P.Position.Y, P.Position.Z, P.YawDeg, P.PitchDeg, P.RollDeg);
    }

    // Ground-truth boxes: oriented box of every actor tagged LidarSimObject (all its visible components).
    for (TActorIterator<AActor> It(GetWorld()); It; ++It)
    {
        AActor* A = *It;
        if (!LidarSim::FRegistry::IsObject(A)) continue;
        const FBox Local = A->CalculateComponentsBoundingBoxInLocalSpace(/*bNonColliding=*/true);
        if (!Local.IsValid) continue;
        const FTransform T = A->GetActorTransform();
        const FVector CenterUe = T.TransformPosition(Local.GetCenter());
        const FVector SizeUe = Local.GetSize() * T.GetScale3D().GetAbs();
        const FVector3f C = LidarSim::ToLidarSimPosition(CenterUe);
        const LidarSim::FPose P = LidarSim::ToLidarSimPose(T);
        Boxes += FString::Printf(TEXT("%d,%d,%s,%s,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.1f\n"), F, Registry.InstanceOf(A),
                                 *LidarSim::FRegistry::NameOf(A).Replace(TEXT(","), TEXT("_")),
                                 *LidarSim::FRegistry::ClassOf(A).Replace(TEXT(","), TEXT("_")), C.X, C.Y, C.Z,
                                 SizeUe.X * 0.01, SizeUe.Y * 0.01, SizeUe.Z * 0.01, P.YawDeg);
    }

    AppendText(TEXT("poses.csv"), Poses);
    AppendText(TEXT("gt_boxes.csv"), Boxes);
    if (F % 10 == 0) WriteClasses();  // new classes can appear while recording
    ++FramesRecorded;
}

void ALidarSimRecorder::WriteClasses() const
{
    if (Folder.IsEmpty()) return;
    FString S = TEXT("label,name,reflectivity\n");
    const TArray<FString>& Names = Registry.GetClassNames();
    for (int32 I = 0; I < Names.Num(); ++I) S += FString::Printf(TEXT("%d,%s,-1\n"), I, *Names[I]);
    FFileHelper::SaveStringToFile(S, *FPaths::Combine(Folder, TEXT("classes.csv")));
}

void ALidarSimRecorder::AppendText(const FString& File, const FString& Text) const
{
    if (Text.IsEmpty()) return;
    FFileHelper::SaveStringToFile(Text, *FPaths::Combine(Folder, File), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM,
                                  &IFileManager::Get(), FILEWRITE_Append);
}

// Same layout as lidarsim's writePLY: binary little endian, x y z intensity (float), sensor label (uchar),
// instance (int32). Windows, Linux and Mac on x64/ARM are all little endian.
bool ALidarSimRecorder::WritePly(const FString& Path, const TArray<LidarSim::FPoint>& Points) const
{
    const FString Header = FString::Printf(
        TEXT("ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\n")
        TEXT("property float intensity\nproperty uchar sensor\nproperty uchar label\nproperty int instance\nend_header\n"),
        Points.Num());
    TArray<uint8> Bytes;
    const FTCHARToUTF8 H(*Header);
    Bytes.Append(reinterpret_cast<const uint8*>(H.Get()), H.Length());
    const int32 Rec = 4 * sizeof(float) + 2 + sizeof(int32);  // 22 bytes per point
    const int32 Start = Bytes.Num();
    Bytes.AddUninitialized(Points.Num() * Rec);
    uint8* Dst = Bytes.GetData() + Start;
    for (const LidarSim::FPoint& P : Points)
    {
        const float V[4] = {P.World.X, P.World.Y, P.World.Z, P.Intensity};
        FMemory::Memcpy(Dst, V, sizeof(V));
        Dst[16] = P.Sensor;
        Dst[17] = P.Label;
        FMemory::Memcpy(Dst + 18, &P.Instance, sizeof(int32));
        Dst += Rec;
    }
    return FFileHelper::SaveArrayToFile(Bytes, *Path);
}
