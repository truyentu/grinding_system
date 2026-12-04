' Source-review copy of vendor small-line example; NOT firmware-compiled.
' Set geometry/profile/timeout only from a reviewed bench setup.
auto:
Dim ReviewOnly
ReviewOnly=1
If ReviewOnly=1 Then
    Print "REVIEW ONLY: execution disabled"
    End
EndIf

Dim Crd,Axes(2),Target1(2),Target2(2),Target3(2),Radius
Dim Feed,Tacc,PathError,LookaheadAcc,Segments,TimeoutS
Dim Result,AbortResult,Opened,State,Space,Stage,StartTick,NowTick
Dim Axis,AxisDone,GroupDone,StopReason
Crd=0
Axes(0)=0
Axes(1)=1
Opened=0
Stage=0
' Zero configuration intentionally prevents using vendor demo numbers on a machine.
Feed=0
Tacc=0
PathError=0
LookaheadAcc=0
Segments=200
TimeoutS=0
Radius=0
Target1(0)=0
Target1(1)=0
Target2(0)=0
Target2(1)=0
Target3(0)=0
Target3(1)=0
If Not(Feed>0 And Tacc>0 And PathError>0 And LookaheadAcc>0 And TimeoutS>0 And Radius>0) Then
    Print "Missing reviewed geometry/profile/timeout configuration"
    End
EndIf
For Axis=0 To 1
    AxisDone=SMCCheckDone(Axis)
    If AxisDone<>1 Then
        Print "Axes are not confirmed stopped"
        End
    EndIf
Next Axis
GroupDone=SMCCheckDoneMulticoor(Crd)
If GroupDone<>1 Then
    Print "Coordinate group is not confirmed available"
    End
EndIf

' Preserve commissioned equiv, servo-enable, ALM, limits and position counters.
' Mode 1 uses T profile; no S-profile request is issued.
Stage=1
Result=SMCContiSetLookAheadMode(Crd,1,Segments,PathError,LookaheadAcc)
If Result<>0 Then
    Goto demo_fail
EndIf
Stage=2
Result=SMCContiOpenList(Crd,2,Axes(0))
If Result<>0 Then
    Goto demo_fail
EndIf
Opened=1
Stage=3
Result=SMCSetVectorProfileUnit(Crd,0,Feed,Tacc,Tacc,0)
If Result<>0 Then
    Goto demo_fail
EndIf
Stage=4
Space=SMCContiRemainSpace(Crd)
If Space<3 Then
    Result=-1
    Goto demo_fail
EndIf
Stage=5
Result=SMCLineUnit(Crd,2,Axes(0),Target1(0),1)
If Result<>0 Then
    Goto demo_fail
EndIf
Stage=6
Result=SMCArcMoveRadiusUnit(Crd,2,Axes(0),Target2(0),Radius,0,0,1)
If Result<>0 Then
    Goto demo_fail
EndIf
Stage=7
Result=SMCLineUnit(Crd,2,Axes(0),Target3(0),1)
If Result<>0 Then
    Goto demo_fail
EndIf
Stage=8
Result=SMCContiStartList(Crd)
If Result<>0 Then
    Goto demo_fail
EndIf
StartTick=ticks
Stage=9
Result=SMCContiCloseList(Crd)
If Result<>0 Then
    Goto demo_fail
EndIf

Stage=10
State=SMCContiGetRunState(Crd)
While State=0
    NowTick=ticks
    If NowTick<StartTick Or NowTick-StartTick>TimeoutS*1000 Then
        Result=-2
        Goto demo_fail
    EndIf
    Delay(10)
    State=SMCContiGetRunState(Crd)
Wend
If State<>2 Then
    Result=State
    Goto demo_fail
EndIf
GroupDone=SMCCheckDoneMulticoor(Crd)
If GroupDone<>1 Then
    Result=-3
    Goto demo_fail
EndIf
For Axis=0 To 1
    AxisDone=SMCCheckDone(Axis)
    If AxisDone<>1 Then
        Result=-4
        Goto demo_fail
    EndIf
    Result=SMCGetStopReason(Axis,StopReason)
    If Result<>0 Then
        Goto demo_fail
    EndIf
    If StopReason<>0 Then
        Result=StopReason
        Goto demo_fail
    EndIf
Next Axis
Print "Demo list stopped normally; target accuracy and physical result not assessed"
End

demo_fail:
Print "List failed at stage/result:",Stage,Result
If Opened=1 Then
    AbortResult=SMCContiStopList(Crd,0)
    Print "Abort requested; verify stopped axes. Abort return:",AbortResult
EndIf
End
