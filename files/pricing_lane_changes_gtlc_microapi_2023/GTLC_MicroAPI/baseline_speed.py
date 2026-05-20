# Lane-changing baseline scenarios (with Gipps and gap acceptance model)
# coding=utf-8

import sys
SITEPACKAGES = "C:\\Python27\\Lib\\site-packages"
sys.path.append(SITEPACKAGES)
import numpy as np
import nashpy as nash
import scipy.stats
from AAPI import *
from PyANGKernel import *

def AAPILoad():
    return 0

def AAPIInit():
    global file_L
    file_L= open('C:/Users/Adminis/Desktop/GTLC_MicroAPI/DetectorData(baseline).txt', 'a')
    return 0

def AAPIManage(time, timeSta, timeTrans, acycle):
    return 0

def getSpeedMs(speed):
    if AKIInfNetGetUnits() == 1: # Metric units
        return speed / 3.6 # convert km/h -> m/s
    else: # English units
        return speed / 2.23694 # convert mph -> m/s
    
def getSpeedModelUnits(speed):
    if AKIInfNetGetUnits() == 1: # Metric units
        return speed * 3.6 # convert m/s -> km/h
    else: # English units
        return speed * 2.23694 # convert m/s -> mph

def getAccelerationMs2(acceleration):
    if AKIInfNetGetUnits() == 1: # Metric units
        return acceleration # it's already m/s2
    else: # English units
        return acceleration * 0.3048 # convert ft/s2 -> m/s2    

def getDistanceM(distance):
    if AKIInfNetGetUnits() == 1: # Metric units
        return distance # it's already m
    else: # English units
        return distance * 0.3048 # convert ft -> m

def AAPIPostManage(time, timeSta, timeTrans, acycle):
    global file_L

    # Record detector information in different lanes
    nbdets=AKIDetGetNumberDetectors() # Number of detectors
    det_id=[AKIDetGetIdDetector(i) for i in range(0,nbdets)]
    Lane = str(AKIGetCurrentSimulationTime()/AKIGetSimulationStepTime())
    speed_One,speed_Two,speed_Three,speed_Four,speed_Five=[],[],[],[],[]
    for j in range(nbdets):
        detector=AKIDetGetPropertiesDetectorById(det_id[j])
        lane_id=detector.IdFirstLane # Get detector lane location
        if lane_id == 1:
            Lane_One=AKIDetGetSpeedAggregatedbyId(det_id[j],0)
            if Lane_One==-3012.0:
                Lane_One=np.nan
            speed_One.append(Lane_One)
        elif lane_id == 2:
            Lane_Two=AKIDetGetSpeedAggregatedbyId(det_id[j],0)
            if Lane_Two==-3012.0:
                Lane_Two=np.nan
            speed_Two.append(Lane_Two)
        elif lane_id == 3:
            Lane_Three=AKIDetGetSpeedAggregatedbyId(det_id[j],0)
            if Lane_Three==-3012.0:
                Lane_Three=np.nan
            speed_Three.append(Lane_Three)
        elif lane_id == 4:
            Lane_Four=AKIDetGetSpeedAggregatedbyId(det_id[j],0)
            if Lane_Four==-3012.0:
                Lane_Four=np.nan
            speed_Four.append(Lane_Four)
        elif lane_id == 5:
            Lane_Five=AKIDetGetSpeedAggregatedbyId(det_id[j],0)
            if Lane_Five==-3012.0:
                Lane_Five=np.nan
            speed_Five.append(Lane_Five)                      

    for k in range(len(speed_One)):
        LaneSpeed_Avg=np.nanmean([speed_One[k],speed_Two[k],speed_Three[k],speed_Four[k],speed_Five[k]]) 
        Lane+='\t'+str(LaneSpeed_Avg)
    Lane+='\n'
      
    file_L.write(Lane)

    return 0

def AAPIEnterVehicle(idveh, idsection):
    return 0

def AAPIEnterVehicleSection(idveh, idsection, atime):
    return 0

def AAPIExitVehicle(idveh, idsection):
    return 0

def AAPIExitVehicleSection(idveh, idsection, atime):
    return 0

def AAPIEnterPedestrian(idPedestrian, destinationCentroid):
    return 0

def AAPIExitPedestrian(idPedestrian, destinationCentroid):
    return 0

def AAPIFinish():
    global file_L

    file_L.close()

    return 0

def AAPIUnLoad():
    return 0

def AAPIPreRouteChoiceCalculation(time, timeSta):
    return 0