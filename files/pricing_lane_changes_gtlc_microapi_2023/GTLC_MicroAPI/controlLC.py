# Game Theory based Lane Changing model without pricing (GTLCwithoutP)
# coding=utf-8

from AAPI import *
from PyANGKernel import *

# --------------------- inputs ----------------------
# section where the vehicles will be controlled
sectionId = 436
# ---------------------------------------------------
#model = GKSystem.getSystem().getActiveModel()
allVehs = list()
reactionTimes = dict()
reactionTimesAtStop = dict()
reactionTimesAtTrafficLight = dict()
sensitivityFactors = dict()
clearances = dict()
desiredSpeeds = dict()
# ---------------------------------------------------

def AAPILoad():
    return 0

def AAPIInit():  
    return 0

def AAPIManage(time, timeSta, timeTrans, acycle):
    global allVehs
    nbVehs = AKIVehStateGetNbVehiclesSection(sectionId,True)
    if nbVehs!=0:
        for a in range(nbVehs):
            nbState = AKIVehStateGetVehicleInfSection(sectionId,a)
            allVehs.append(nbState.idVeh)
    return 0

def AAPIPostManage(time, timeSta, timeTrans, acycle):
    global allVehs
    if allVehs:
        for i in range(len(allVehs)):
            AKIVehTrackedModifyLane(allVehs[i],0)
    allVehs=[]
    return 0

def AAPIEnterVehicle(idveh, idsection):
    return 0

def AAPIEnterVehicleSection(idveh, idsection, atime):
    # Set every vehicle that enters the section as tracked to be able to modify their parameters
    if idsection == sectionId:
        AKIVehSetAsTracked(idveh)
        vehicleParameters = AKIVehTrackedGetStaticInf(idveh)
        reactionTimes[idveh] = vehicleParameters.reactionTime
        reactionTimesAtStop[idveh] = vehicleParameters.reactionTimeAtStop
        reactionTimesAtTrafficLight[idveh] = vehicleParameters.reactionTimeAtTrafficLight
        sensitivityFactors[idveh] = vehicleParameters.sensitivityFactor
        clearances[idveh] = vehicleParameters.minDistanceVeh # m or ft
        sectionParameters = AKIInfNetGetSectionANGInf(idsection)
        desiredSpeeds[idveh] = min(vehicleParameters.maxDesiredSpeed, vehicleParameters.speedAcceptance * sectionParameters.speedLimit)
    return 0

def AAPIExitVehicle(idveh, idsection):
    return 0

def AAPIExitVehicleSection(idveh, idsection, atime):
    # Set every vehicle that exits the section as non-tracked
    if idsection == sectionId:
        AKIVehSetAsNoTracked(idveh)
        del reactionTimes[idveh]
        del reactionTimesAtStop[idveh]
        del reactionTimesAtTrafficLight[idveh]
        del sensitivityFactors[idveh]
        del clearances[idveh]
        del desiredSpeeds[idveh]
    return 0

def AAPIEnterPedestrian(idPedestrian, destinationCentroid):
    return 0

def AAPIExitPedestrian(idPedestrian, destinationCentroid):
    return 0

def AAPIFinish():
    return 0

def AAPIUnLoad():
    return 0

def AAPIPreRouteChoiceCalculation(time, timeSta):
    return 0