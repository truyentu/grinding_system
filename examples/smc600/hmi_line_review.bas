' SMC604-BAS / SMC606-BAS source-review example. NOT firmware-compiled.
' Adapted from vendor HMI example 5. See README.md before any commissioning.
' Protocol v1 adds commit REG200, ack REG201, state REG202, result REG203.
' Existing vendor .mtp does NOT implement this protocol.
auto:
Dim ReviewOnly
ReviewOnly=1
If ReviewOnly=1 Then
    Print "REVIEW ONLY: execution disabled"
    End
EndIf

Dim Crd,Axes(4),Axis,RequestSeq,LastSeq,Command,AppResult,NativeResult
Dim JobState,JobMode,JobCount,JobFeed,JobTacc,JobTdec,JobTimeout,JobStart
Dim Target(4),Ready,Stable,DistanceSum,GroupDone,AxisDone,AllDone
Dim StopReason,ReasonsOk,Fatal,StopResult,TickNow,FirstError
Crd=0
For Axis=0 To 3
    Axes(Axis)=Axis
Next Axis
JobState=0
JobCount=4
NativeResult=0
LastSeq=modbus_reg(200)
modbus_reg(201)=LastSeq
modbus_reg(202)=JobState
modbus_reg(203)=0
modbus_reg(204)=1
modbus_reg(207)=0
modbus_reg(208)=0
modbus_reg(209)=0
modbus_reg(210)=0
' No servo-enable, alarm-disable, scale, position-reset or home writes here.
' Commission scale, drive/limit protection and physical bounds separately.

While 1
    RequestSeq=modbus_reg(200)
    If RequestSeq<>LastSeq Then
        Command=modbus_reg(1)
        AppResult=0
        NativeResult=0
        If Command=1 Then
            If JobState=1 Or JobState=5 Then
                AppResult=1001
            Else
                Ready=1
                For Axis=0 To 3
                    AxisDone=SMCCheckDone(Axis)
                    If AxisDone<>1 Then
                        Ready=0
                    EndIf
                Next Axis
                GroupDone=SMCCheckDoneMulticoor(Crd)
                If GroupDone<>1 Then
                    Ready=0
                EndIf
                If Ready=0 Then
                    AppResult=1001
                Else
                    JobMode=modbus_reg(0)
                    For Axis=0 To 3
                        Target(Axis)=modbus_ieee(20+2*Axis)
                    Next Axis
                    JobFeed=modbus_ieee(30)
                    JobTacc=modbus_ieee(32)
                    JobTdec=modbus_ieee(34)
                    JobTimeout=modbus_ieee(36)
                    Stable=1
                    If RequestSeq<>modbus_reg(200) Then
                        Stable=0
                    EndIf
                    If JobMode<0 Or JobMode>2 Then
                        Stable=0
                    EndIf
                    If Not(JobFeed>0 And JobFeed<1000000000) Then
                        Stable=0
                    EndIf
                    If Not(JobTacc>0 And JobTacc<=60 And JobTdec>0 And JobTdec<=60) Then
                        Stable=0
                    EndIf
                    If Not(JobTimeout>0 And JobTimeout<=3600) Then
                        Stable=0
                    EndIf
                    JobCount=JobMode+2
                    DistanceSum=0
                    If Stable=1 Then
                        For Axis=0 To JobCount-1
                            If Not(Abs(Target(Axis))<1000000000) Then
                                Stable=0
                            EndIf
                            DistanceSum=DistanceSum+Abs(Target(Axis))
                        Next Axis
                        If DistanceSum<=0 Then
                            Stable=0
                        EndIf
                    EndIf
                    If Stable=0 Then
                        AppResult=1002
                    Else
                        NativeResult=SMCSetVectorProfileUnit(Crd,0,JobFeed,JobTacc,JobTdec,0)
                        If NativeResult=0 Then
                            NativeResult=SMCSetVectorSprofile(Crd,0,0)
                        EndIf
                        If NativeResult=0 Then
                            NativeResult=SMCSetVectorDecStopTime(Crd,JobTdec)
                        EndIf
                        If NativeResult=0 Then
                            NativeResult=SMCLineUnit(Crd,JobCount,Axes(0),Target(0),0)
                        EndIf
                        If NativeResult=0 Then
                            JobState=1
                            JobStart=ticks
                            modbus_reg(208)=RequestSeq
                        Else
                            AppResult=1003
                            JobState=4
                            StopResult=SMCStopMulticoor(Crd,0)
                            modbus_reg(210)=StopResult
                        EndIf
                    EndIf
                EndIf
            EndIf
        ElseIf Command=2 Or Command=3 Then
            If JobState=1 Or JobState=5 Then
                NativeResult=SMCStopMulticoor(Crd,Command-2)
                If NativeResult=0 Then
                    JobState=5
                Else
                    AppResult=1003
                    JobState=4
                EndIf
            Else
                AppResult=1004
            EndIf
        Else
            AppResult=1004
        EndIf
        modbus_reg(203)=AppResult
        modbus_reg(207)=NativeResult
        modbus_reg(202)=JobState
        LastSeq=RequestSeq
        modbus_reg(201)=RequestSeq
    EndIf

    If JobState=1 Or JobState=5 Then
        Fatal=0
        FirstError=0
        TickNow=ticks
        If TickNow<JobStart Or TickNow-JobStart>JobTimeout*1000 Then
            Fatal=1
            modbus_reg(203)=1005
        EndIf
        GroupDone=SMCCheckDoneMulticoor(Crd)
        If GroupDone<>0 And GroupDone<>1 Then
            Fatal=1
            FirstError=GroupDone
        EndIf
        AllDone=1
        For Axis=0 To JobCount-1
            AxisDone=SMCCheckDone(Axis)
            If AxisDone<>1 Then
                AllDone=0
            EndIf
            If AxisDone<>0 And AxisDone<>1 Then
                Fatal=1
                If FirstError=0 Then
                    FirstError=AxisDone
                EndIf
            EndIf
        Next Axis
        If AllDone=1 And GroupDone=1 Then
            ReasonsOk=1
            For Axis=0 To JobCount-1
                NativeResult=SMCGetStopReason(Axis,StopReason)
                If NativeResult<>0 Then
                    ReasonsOk=0
                    If FirstError=0 Then
                        FirstError=NativeResult
                    EndIf
                Else
                    If JobState=1 And StopReason<>0 Then
                        ReasonsOk=0
                        modbus_reg(209)=StopReason
                    EndIf
                    If JobState=5 And StopReason<>0 And StopReason<>13 And StopReason<>14 Then
                        ReasonsOk=0
                        modbus_reg(209)=StopReason
                    EndIf
                EndIf
            Next Axis
            If ReasonsOk=0 Then
                Fatal=1
            Else
                If JobState=1 Then
                    JobState=2
                Else
                    JobState=3
                EndIf
            EndIf
        EndIf
        If Fatal=1 Then
            StopResult=SMCStopMulticoor(Crd,0)
            JobState=4
            modbus_reg(210)=StopResult
            If FirstError<>0 Then
                modbus_reg(207)=FirstError
            EndIf
            If modbus_reg(203)<>1005 Then
                modbus_reg(203)=1006
            EndIf
        EndIf
    EndIf

    AllDone=1
    For Axis=0 To 3
        modbus_ieee(50+2*Axis)=SMCGetPositionUnit(Axis)
        AxisDone=SMCCheckDone(Axis)
        If AxisDone<>1 Then
            AllDone=0
        EndIf
    Next Axis
    modbus_bit(0)=AllDone
    modbus_reg(202)=JobState
    Delay(10)
Wend
