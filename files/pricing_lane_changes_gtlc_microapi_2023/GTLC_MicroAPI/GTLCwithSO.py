# Game Theory based Lane Changing model without pricing (GTLCwithoutP)
# coding=utf-8

import sys
import operator
SITEPACKAGES = "C:\\Python27\\Lib\\site-packages"
sys.path.append(SITEPACKAGES)
import numpy as np
import nashpy as nash
import scipy.stats
from scipy.optimize import minimize
from AAPI import *
from PyANGKernel import *

# --------------------- inputs ----------------------
# section where the vehicles will be controlled
sectionId = [2608,2611,436,2614,2615]
# Desired average acceleration and deceleration
acc,dacc = 1.0,-2.0
# Calibrated parameters for GT model
beta = [-2.383,8.748,-1.809,4.039,9.412]
# Calibrated parameters for the severity function
thc1,thc2,thc3,thc4,thc5,wlc=-2.70,-0.95,0.67,1.56,2.53,5.69*10**(-8)
# Reaction time
R=1.677
# Calibrated ratio of SVOL and VOS
phi=-8.317*10**(2)
VOS=0.75*10**(-2) # Assume VOT=$10/hour
# ---------------------------------------------------
#model = GKSystem.getSystem().getActiveModel()
MergingVehs = list()
LagVehs = list()
LeadVehs = list()
allVehs = list()
LaneOneVehs = list()
LaneTwoVehs = list()
LaneThreeVehs = list()
LaneFourVehs = list()
LaneFiveVehs = list()
LaneSixVehs = list()
ExitVehs = list()
P = list()
Q = list()
tauP=list()
tauR=list()
reactionTimes = dict()
headwayMin = dict()
sensitivityFactors = dict()
maxDesiredSpeed = dict()
desiredSpeeds = dict()
# ---------------------------------------------------

def AAPILoad():
    return 0

def AAPIInit():
    global file_L
    file_L= open('C:/Users/Adminis/Desktop/GTLC_MicroAPI/DetectorData(withSO).txt', 'a')
    return 0


# finding the lag and lead vehicle in the target lane
def getFL(s_id):
    global nbVehs, LaneOneVehs, LaneTwoVehs, LaneThreeVehs, LaneFourVehs, LaneFiveVehs
    L_xPos,Ll_xPos,Lr_xPos=[],[],[]
    desiredDistance, minDistance= 50.0, 10.0 # m

    mState = AKIVehTrackedGetInf(s_id)
    mState_xPos=getDistanceM(mState.xCurrentPosBack)

    if mState.numberLane == 1 and LaneTwoVehs:
        for m in range(len(LaneTwoVehs)):
            lState = AKIVehTrackedGetInf(LaneTwoVehs[m])
            lstate_xPos=getDistanceM(lState.xCurrentPos)
            L_xPos.append(lstate_xPos)
        diff_Pos = [mState_xPos-x for x in L_xPos]
        if not diff_Pos:
            return 0,0
        else:
            if [y for y in diff_Pos if y > 0] and [y for y in diff_Pos if y < 0]:
                pos_min = diff_Pos.index(min(y for y in diff_Pos if y > 0))
                pos_max = diff_Pos.index(max(y for y in diff_Pos if y < 0))
                if minDistance <= min(y for y in diff_Pos if y > 0) <= desiredDistance and \
                    2*minDistance <= abs(max(y for y in diff_Pos if y < 0)) <= 2*(desiredDistance):
                    f_id=LaneTwoVehs[pos_min]
                    l_id=LaneTwoVehs[pos_max]
                    return f_id,l_id
                else:
                    return 0,0     
            else:
                return 0,0

    elif mState.numberLane == 2 and LaneOneVehs and LaneThreeVehs:
        for m in range(min(len(LaneOneVehs),len(LaneThreeVehs))):
            lStatel = AKIVehTrackedGetInf(LaneOneVehs[m])
            lstatel_xPos=getDistanceM(lStatel.xCurrentPos)
            Ll_xPos.append(lstatel_xPos)
            lStater = AKIVehTrackedGetInf(LaneThreeVehs[m])
            lstater_xPos=getDistanceM(lStater.xCurrentPos)
            Lr_xPos.append(lstater_xPos)
        diffl_Pos = [mState_xPos-x for x in Ll_xPos]
        diffr_Pos = [mState_xPos-x for x in Lr_xPos]
        if [y for y in diffl_Pos if y > 0] and [y for y in diffr_Pos if y > 0]:
            xl_dummy = min(y for y in diffl_Pos if y > 0)
            xr_dummy = min(y for y in diffr_Pos if y > 0)
            if xl_dummy>=xr_dummy:
                diff_Pos=diffl_Pos
                lane_ind=0
            elif xl_dummy<xr_dummy:
                diff_Pos=diffr_Pos
                lane_ind=1
        else:
            return 0,0                      
        if not diff_Pos:
            return 0,0
        else:
            if [y for y in diff_Pos if y > 0] and [y for y in diff_Pos if y < 0]:
                pos_min = diff_Pos.index(min(y for y in diff_Pos if y > 0))
                pos_max = diff_Pos.index(max(y for y in diff_Pos if y < 0))
                if lane_ind==0:
                    if minDistance <= min(y for y in diff_Pos if y > 0) <= desiredDistance and \
                        2*minDistance <= abs(max(y for y in diff_Pos if y < 0)) <= 2*(desiredDistance):
                        f_id=LaneOneVehs[pos_min]
                        l_id=LaneOneVehs[pos_max]
                        return f_id,l_id
                    else:
                        return 0,0    
                elif lane_ind==1:
                    if minDistance <= min(y for y in diff_Pos if y > 0) <= desiredDistance and \
                        2*minDistance <= abs(max(y for y in diff_Pos if y < 0)) <= 2*(desiredDistance):
                        f_id=LaneThreeVehs[pos_min]
                        l_id=LaneThreeVehs[pos_max]
                        return f_id,l_id
                    else:
                        return 0,0    
                else:
                    return 0,0   
            else:
                return 0,0

    elif mState.numberLane == 3 and LaneTwoVehs and LaneFourVehs:
        for m in range(min(len(LaneTwoVehs),len(LaneFourVehs))):
            lStatel = AKIVehTrackedGetInf(LaneTwoVehs[m])
            lstatel_xPos=getDistanceM(lStatel.xCurrentPos)
            Ll_xPos.append(lstatel_xPos)
            lStater = AKIVehTrackedGetInf(LaneFourVehs[m])
            lstater_xPos=getDistanceM(lStater.xCurrentPos)
            Lr_xPos.append(lstater_xPos)
        diffl_Pos = [mState_xPos-x for x in Ll_xPos]
        diffr_Pos = [mState_xPos-x for x in Lr_xPos]
        if [y for y in diffl_Pos if y > 0] and [y for y in diffr_Pos if y > 0]:
            xl_dummy = min(y for y in diffl_Pos if y > 0)
            xr_dummy = min(y for y in diffr_Pos if y > 0)
            if xl_dummy>=xr_dummy:
                diff_Pos=diffl_Pos
                lane_ind=0
            elif xl_dummy<xr_dummy:
                diff_Pos=diffr_Pos
                lane_ind=1
        else:
            return 0,0                     
        if not diff_Pos:
            return 0,0
        else:
            if [y for y in diff_Pos if y > 0] and [y for y in diff_Pos if y < 0]:
                pos_min = diff_Pos.index(min(y for y in diff_Pos if y > 0))
                pos_max = diff_Pos.index(max(y for y in diff_Pos if y < 0))
                if lane_ind==0:
                    if minDistance <= min(y for y in diff_Pos if y > 0) <= desiredDistance and \
                        2*minDistance <= abs(max(y for y in diff_Pos if y < 0)) <= 2*(desiredDistance):
                        f_id=LaneTwoVehs[pos_min]
                        l_id=LaneTwoVehs[pos_max]
                        return f_id,l_id
                    else:
                        return 0,0    
                elif lane_ind==1:
                    if minDistance <= min(y for y in diff_Pos if y > 0) <= desiredDistance and \
                        2*minDistance <= abs(max(y for y in diff_Pos if y < 0)) <= 2*(desiredDistance):
                        f_id=LaneFourVehs[pos_min]
                        l_id=LaneFourVehs[pos_max]
                        return f_id,l_id
                    else:
                        return 0,0    
                else:
                    return 0,0   
            else:
                return 0,0

    elif mState.numberLane == 4 and LaneThreeVehs and LaneFiveVehs:        
        for m in range(min(len(LaneThreeVehs),len(LaneFiveVehs))):
            lStatel = AKIVehTrackedGetInf(LaneThreeVehs[m])
            lstatel_xPos=getDistanceM(lStatel.xCurrentPos)
            Ll_xPos.append(lstatel_xPos)
            lStater = AKIVehTrackedGetInf(LaneFiveVehs[m])
            lstater_xPos=getDistanceM(lStater.xCurrentPos)
            Lr_xPos.append(lstater_xPos)
        diffl_Pos = [mState_xPos-x for x in Ll_xPos]
        diffr_Pos = [mState_xPos-x for x in Lr_xPos]
        if [y for y in diffl_Pos if y > 0] and [y for y in diffr_Pos if y > 0]:
            xl_dummy = min(y for y in diffl_Pos if y > 0)
            xr_dummy = min(y for y in diffr_Pos if y > 0)
            if xl_dummy>=xr_dummy:
                diff_Pos=diffl_Pos
                lane_ind=0
            elif xl_dummy<xr_dummy:
                diff_Pos=diffr_Pos
                lane_ind=1
        else:
            return 0,0       
        if not diff_Pos:
            return 0,0
        else:
            if [y for y in diff_Pos if y > 0] and [y for y in diff_Pos if y < 0]:
                pos_min = diff_Pos.index(min(y for y in diff_Pos if y > 0))
                pos_max = diff_Pos.index(max(y for y in diff_Pos if y < 0))
                if lane_ind==0:
                    if minDistance <= min(y for y in diff_Pos if y > 0) <= desiredDistance and \
                        2*minDistance <= abs(max(y for y in diff_Pos if y < 0)) <= 2*(desiredDistance):
                        f_id=LaneThreeVehs[pos_min]
                        l_id=LaneThreeVehs[pos_max]
                        return f_id,l_id
                    else:
                        return 0,0    
                elif lane_ind==1:
                    if minDistance <= min(y for y in diff_Pos if y > 0) <= desiredDistance and \
                        2*minDistance <= abs(max(y for y in diff_Pos if y < 0)) <= 2*(desiredDistance):
                        f_id=LaneFiveVehs[pos_min]
                        l_id=LaneFiveVehs[pos_max]
                        return f_id,l_id
                    else:
                        return 0,0    
                else:
                    return 0,0   
            else:
                return 0,0

    elif mState.numberLane == 5 and LaneFourVehs:
        for m in range(len(LaneFourVehs)):
            lState = AKIVehTrackedGetInf(LaneFourVehs[m])
            lstate_xPos=getDistanceM(lState.xCurrentPos)
            L_xPos.append(lstate_xPos)
        diff_Pos = [mState_xPos-x for x in L_xPos]
        if not diff_Pos:
            return 0,0
        else:
            if [y for y in diff_Pos if y > 0] and [y for y in diff_Pos if y < 0]:
                pos_min = diff_Pos.index(min(y for y in diff_Pos if y > 0))
                pos_max = diff_Pos.index(max(y for y in diff_Pos if y < 0))
                if minDistance <= min(y for y in diff_Pos if y > 0) <= desiredDistance and \
                    2*minDistance <= abs(max(y for y in diff_Pos if y < 0)) <= 2*(desiredDistance):
                    f_id=LaneFourVehs[pos_min]
                    l_id=LaneFourVehs[pos_max]
                    return f_id,l_id
                else:
                    return 0,0     
            else:
                return 0,0  
    else:
        return 0,0  

def IS(dv,w1,w2):
    dv1,dv2=-w2*(-dv)/(w1+w2),w1*(-dv)/(w1+w2)
    WL1=0.5*(w1/w2)**(-0.8+1)/(1+(w1/w2)**(-0.8))*(w1+w2)*dv1**2
    WL2=0.5*(w2/w1)**(-0.8+1)/(1+(w2/w1)**(-0.8))*(w1+w2)*dv2**2
    ps11=1/(1+np.exp(-thc1+wlc*WL1))
    ps12=1/(1+np.exp(-thc2+wlc*WL1))-ps11 
    ps13=1/(1+np.exp(-thc3+wlc*WL1))-ps11-ps12
    ps14=1/(1+np.exp(-thc4+wlc*WL1))-ps11-ps12-ps13
    ps15=1/(1+np.exp(-thc5+wlc*WL1))-ps11-ps12-ps13-ps14
    ps16=1-1/(1+np.exp(-thc5+wlc*WL1))
    ps21=1/(1+np.exp(-thc1+wlc*WL2))
    ps22=1/(1+np.exp(-thc2+wlc*WL2))-ps21
    ps23=1/(1+np.exp(-thc3+wlc*WL2))-ps21-ps22
    ps24=1/(1+np.exp(-thc4+wlc*WL2))-ps21-ps22-ps23 
    ps25=1/(1+np.exp(-thc5+wlc*WL2))-ps21-ps22-ps23-ps24
    ps26=1-1/(1+np.exp(-thc5+wlc*WL2))
    ps1=np.array([ps11, ps12, ps13, ps14, ps15, ps16]) 
    ps2=np.array([ps21, ps22, ps23, ps24, ps25, ps26])
    psmax1,psmax2 = max(ps1),max(ps2)
    MAIS1,MAIS2 = np.argmax(ps1),np.argmax(ps2)
    return IC(MAIS1,psmax1), IC(MAIS2,psmax2)

def IC(MAIS,psmax):
        if MAIS==0:
            return psmax*0.003
        elif MAIS==1:   
            return psmax*0.047
        elif MAIS==2:  
            return psmax*0.105
        elif MAIS==3:  
            return psmax*0.266
        elif MAIS==4:
            return psmax*0.593
        elif MAIS==5:
            return psmax

def calTTC(dv,d):
    thre=4.0
    if dv<=0.0:
        return np.inf 
    else:
        TTC=d/dv
        if TTC<=thre:
            return 0.0
        else:
            return TTC


def vo(dx):
    vf,xj,tau=33.0,8.21,1.78 # Free-flow speed, jam distance, and wave trip time
    if ((dx-xj)/tau)<15.0:
        return 15.0
    elif ((dx-xj)/tau)>vf:
        return vf
    else:
        return (dx-xj)/tau # m/s                 

def PrLim(P):
    if P<0.0:
        P=0.0
    elif P>1.0:
        P=1.0
    return P 

def veh_lane(lane_id):
    global LaneOneVehs, LaneTwoVehs, LaneThreeVehs, LaneFourVehs, LaneFiveVehs
    if lane_id==1:
        return LaneOneVehs
    elif lane_id==2:
        return LaneTwoVehs
    elif lane_id==3:
        return LaneThreeVehs
    elif lane_id==4:
        return LaneFourVehs
    elif lane_id==5:
        return LaneFiveVehs

def AAPIManage(time, timeSta, timeTrans, acycle):
    global nbVehs, allVehs, MergingVehs, LagVehs, LeadVehs, P, Q, LaneOneVehs, LaneTwoVehs, LaneThreeVehs, LaneFourVehs, LaneFiveVehs, LaneSixVehs, ExitVehs, tauP, tauR
    for j in range(len(sectionId)):
        nbVehs = AKIVehStateGetNbVehiclesSection(sectionId[j],True)
        if nbVehs!=0:
            # Sort vehicles by their lanes
            for a in range(nbVehs):
                nbState = AKIVehStateGetVehicleInfSection(sectionId[j],a)
                nbsState = AKIVehGetVehicleStaticInfSection(sectionId[j],a)
                if nbState.numberLane == 1:
                    LaneOneVehs.append(nbState.idVeh)
                    allVehs.append(nbState.idVeh) 
                elif nbState.numberLane == 2:
                    LaneTwoVehs.append(nbState.idVeh)
                    allVehs.append(nbState.idVeh) 
                elif nbState.numberLane == 3:
                    LaneThreeVehs.append(nbState.idVeh)
                    allVehs.append(nbState.idVeh) 
                elif nbState.numberLane == 4:
                    LaneFourVehs.append(nbState.idVeh)
                    allVehs.append(nbState.idVeh) 
                elif nbState.numberLane == 5:
                    LaneFiveVehs.append(nbState.idVeh)
                    allVehs.append(nbState.idVeh)  
                elif nbState.numberLane == 6:
                    LaneSixVehs.append(nbState.idVeh) 
                if nbsState.centroidDest == 2620: 
                    ExitVehs.append(nbState.idVeh)  

                parameters = AKIVehTrackedGetStaticInf(nbState.idVeh)
                parameters.reactionTime = AKIGetSimulationStepTime()
                parameters.sensitivityFactor = 1.0
                parameters.headwayMin = 2.5
                AKIVehTrackedSetStaticInf(nbState.idVeh, parameters) 

            # Find all game matches and their repective players                
            for b in range(len(allVehs)): 
                m_id=allVehs[b]
                l_id,lead_id=getFL(m_id)
                MState = AKIVehTrackedGetInf(m_id)
                LState = AKIVehTrackedGetInf(l_id)
                m_speed= getSpeedMs(MState.CurrentSpeed)
                l_speed= getSpeedMs(LState.CurrentSpeed)
            # Make sure only one merging vehicle and one lag vehicle in each game at the same time, and they dont brake to stop
                if (l_id != 0) and (lead_id != 0) and (m_id not in LagVehs) and (l_id not in LagVehs) and (m_id not in ExitVehs)\
                    and (m_id not in LaneSixVehs) and (l_id not in LaneSixVehs) and (m_speed != 0.0) and (l_speed != 0.0):
                    MergingVehs.append(m_id)
                    LagVehs.append(l_id)
                    LeadVehs.append(lead_id)
    if len(MergingVehs):
        # For each game in the section
        lower_mass,upper_mass=800.0,2000.0
        mu_mass,sigma_mass=1400.0,200.0
        M_m = scipy.stats.truncnorm.rvs(
          (lower_mass-mu_mass)/sigma_mass,(upper_mass-mu_mass)/sigma_mass,loc=mu_mass,scale=sigma_mass,size=len(MergingVehs))
        M_t = scipy.stats.truncnorm.rvs(
          (lower_mass-mu_mass)/sigma_mass,(upper_mass-mu_mass)/sigma_mass,loc=mu_mass,scale=sigma_mass,size=len(LagVehs))
        M_l = scipy.stats.truncnorm.rvs(
          (lower_mass-mu_mass)/sigma_mass,(upper_mass-mu_mass)/sigma_mass,loc=mu_mass,scale=sigma_mass,size=len(LeadVehs))

        # lower_VOT,upper_VOT=5.0/3600.0,25.0/3600.0
        # mu_VOT,sigma_VOT=15.0/3600.0,2.0/3600.0
        # VOT_M = scipy.stats.truncnorm.rvs(
        #   (lower_VOT-mu_VOT)/sigma_VOT,(upper_VOT-mu_VOT)/sigma_VOT,loc=mu_VOT,scale=sigma_VOT,size=len(MergingVehs))
        # VOT_T = scipy.stats.truncnorm.rvs(
        #   (lower_VOT-mu_VOT)/sigma_VOT,(upper_VOT-mu_VOT)/sigma_VOT,loc=mu_VOT,scale=sigma_VOT,size=len(LagVehs))
        # System-optimal pricing rules
        def SO(tau_X): # tau_X[0]: Penalty; tau_X[1]: Reward
            CL_xPos,TL_xPos,P_NE,Q_NE,P_SO,Q_SO=[],[],[],[],[],[]
            for i in range(len(MergingVehs)):
                # Get the current state of the vehicle and that of its lag
                MergingState = AKIVehTrackedGetInf(MergingVehs[i])
                LagState = AKIVehTrackedGetInf(LagVehs[i])
                LeadState = AKIVehTrackedGetInf(LeadVehs[i])

                # Calculating the payoffs
                V_M = getSpeedMs(MergingState.CurrentSpeed) # m/s
                V_L = getSpeedMs(LagState.CurrentSpeed)    # m/s
                V_Lead = getSpeedMs(LeadState.CurrentSpeed)    # m/s
                dt = AKIGetSimulationStepTime() # 0.8 seconds
                vmo=vo(getDistanceM(LeadState.xCurrentPos - MergingState.xCurrentPos)) 
                vlo_s=vo(getDistanceM(LeadState.xCurrentPos - LagState.xCurrentPos)) 
                vlo_c=vo(getDistanceM(MergingState.xCurrentPos - LagState.xCurrentPos))

                d_mt= getDistanceM(MergingState.xCurrentPos - LagState.xCurrentPos)
                d_lm= getDistanceM(LeadState.xCurrentPos - MergingState.xCurrentPos)
                d_lt= getDistanceM(LeadState.xCurrentPos - LagState.xCurrentPos)
                dv_lm,dv_mt,dv_lt=V_Lead-V_M,V_M-V_L,V_Lead-V_L

                TTC_11mt,TTC_12mt=calTTC(vlo_s-vmo,d_mt+dt*(vmo-vlo_s)),calTTC(V_L-V_M,d_mt+dt*(V_M-V_L)) 
                TTC_11lm,TTC_12lm=calTTC(vmo-V_Lead,d_lm+dt*(V_Lead-vmo)),calTTC(V_M-V_Lead,d_lm+dt*(V_Lead-V_M))
                TTC_11lt,TTC_12lt=calTTC(vlo_s-V_Lead,d_lt+dt*(V_Lead-vlo_s)),calTTC(V_L-V_Lead,d_lt+dt*(V_Lead-V_L))
                psi_11mt_m, psi_11mt_t=IS(vmo-vlo_s,M_m[i],M_t[i])
                psi_12mt_m, psi_12mt_t=IS(V_M-V_L,M_m[i],M_t[i])
                _, psi_11lm_m=IS(V_Lead-vmo,M_l[i],M_m[i])
                _, psi_12lm_m=IS(dv_lm,M_l[i],M_m[i])
                _, psi_11lt_t=IS(V_Lead-vlo_s,M_l[i],M_t[i]) 
                _, psi_12lt_t=IS(dv_lt,M_l[i],M_t[i])

                if TTC_11mt==0.0 and TTC_11lm==0.0:
                    S11_M=phi
                    S11_T=phi
                elif TTC_11lm==0.0:
                    S11_M=phi
                    S11_T=np.exp(-(TTC_11mt**2/(2*R**2)))*psi_11mt_t*phi
                else:        
                    S11_M=(np.exp(-(TTC_11mt**2/(2*R**2)))*psi_11mt_m+np.exp(-(TTC_11lm**2/(2*R**2)))*psi_11lm_m)*phi
                    S11_T=np.exp(-(TTC_11mt**2/(2*R**2)))*psi_11mt_t*phi

                if TTC_12mt==0.0 and TTC_12lm==0.0:
                    S12_M=phi
                    S12_T=phi
                elif TTC_12mt==0.0:
                    S12_M=phi
                    S12_T=np.exp(-(TTC_12mt**2/(2*R**2)))*psi_12mt_t*phi
                else:
                    S12_M=(np.exp(-(TTC_12mt**2/(2*R**2)))*psi_12mt_m+np.exp(-(TTC_12lm**2/(2*R**2)))*psi_12lm_m)*phi
                    S12_T=np.exp(-(TTC_12mt**2/(2*R**2)))*psi_12mt_t*phi

                if TTC_11lt==0.0:
                    S21_T=phi
                else:    
                    S21_T=np.exp(-(TTC_11lt**2/(2*R**2)))*psi_11lt_t*phi

                if TTC_12lt==0.0:
                    S22_T=phi
                else:
                    S22_T=np.exp(-(TTC_12lt**2/(2*R**2)))*psi_12lt_t*phi

                C11_M = (beta[0]+beta[1]*(vmo-V_M)+S11_M)*VOS
                C12_M = (beta[0]+beta[1]*(vmo-V_M)+S12_M)*VOS
                C21_M,C22_M = 0.0,0.0
                C11_T = (beta[2]+beta[3]*(vlo_s-V_L)+S11_T)*VOS
                C12_T = (beta[4]*(vlo_c-V_L)+S12_T)*VOS
                C21_T = (0.0+S21_T)*VOS
                C22_T = (beta[4]*(vlo_c-V_L)+S22_T)*VOS

                # K_c=15.0
                # M = np.array([[C11_M-tau_X[0],C12_M-tau_X[0]],[C21_M,C22_M]])
                # T = np.array([[C11_T,C12_T+tau_X[1]],[C21_T,C22_T+tau_X[1]]])
                # rps = nash.Game(M,T)
                # try:  
                #     sol = rps.lemke_howson(initial_dropped_label=0)
                #     P_NE = sol[0][0]
                #     Q_NE = sol[1][0]
                # except: # to avoid collisions
                #     P_NE = 0.5
                #     Q_NE = 0.5 
                try:
                    # Pure Strategy
                    if (C11_M - tau_X[0] > C21_M) and (C12_M - tau_X[0] > C22_M):
                        p_NE = 1.0
                    elif (C11_M - tau_X[0] < C21_M) and (C12_M - tau_X[0] < C22_M):
                        p_NE = 0.0
                    # Mixed Strategy
                    else:
                        p_NE = (C22_T - C21_T + tau_X[1]) / (C22_T - C21_T + C11_T - C12_T)
                        p_NE = PrLim(p_NE)
                    # Degenerate Cases
                except:
                    p_NE = 0.5
                try:
                    # Pure Strategy
                    if (C11_T > C12_T + tau_X[1]) and (C21_T > C22_T + tau_X[1]):
                        q_NE = 1.0
                    elif (C11_T < C12_T + tau_X[1]) and (C21_T < C22_T + tau_X[1]):
                        q_NE = 0.0
                    # Mixed Strategy
                    else:
                        q_NE = (C22_M - C12_M + tau_X[0]) / (C22_M - C12_M + C11_M - C21_M)
                        q_NE = PrLim(q_NE)
                    # Degenerate Cases
                except:
                    q_NE = 0.5
                P_NE.append(p_NE)
                Q_NE.append(q_NE)

                CL_LaneVehs=veh_lane(MergingState.numberLane)
                Merging_xPos=getDistanceM(MergingState.xCurrentPos)
                TL_LaneVehs=veh_lane(LagState.numberLane)
                r=100.0

                for m in range(len(CL_LaneVehs)): 
                    laneState = AKIVehTrackedGetInf(CL_LaneVehs[m])
                    laneState_xPos = getDistanceM(laneState.xCurrentPos)
                    CL_xPos.append(laneState_xPos)
                diff_Pos = [x-Merging_xPos for x in CL_xPos] 
                CL_diff_Pos = filter(lambda c: -r<=c<=r, diff_Pos)
                if len(CL_diff_Pos)>3:
                    CL_d=[CL_diff_Pos[i+1]-CL_diff_Pos[i] for i in range(len(CL_diff_Pos)-1)]
                    CL_k=1/np.mean(CL_d)
                else:
                    CL_k=0
                for n in range(len(TL_LaneVehs)): 
                    laneState = AKIVehTrackedGetInf(TL_LaneVehs[n])
                    laneState_xPos = getDistanceM(laneState.xCurrentPos)
                    TL_xPos.append(laneState_xPos)
                diff_Pos = [x-Merging_xPos for x in TL_xPos] 
                TL_diff_Pos = filter(lambda c: -r<=c<=r, diff_Pos)
                TL_diff_Pos=np.delete(TL_diff_Pos,np.where(TL_diff_Pos==0.0))
                if len(TL_diff_Pos)>3:
                    TL_d=[TL_diff_Pos[i+1]-TL_diff_Pos[i] for i in range(len(TL_diff_Pos)-1)]
                    TL_k=1/np.mean(TL_d)
                else:
                    TL_k=0

                if (not CL_k) and (not TL_k):
                    # if TL_k<=K_c<=CL_k or K_c<=TL_k<=CL_k:
                    if TL_k<CL_k:
                        p_SO=1.0
                    else:
                        p_SO=0.0                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                     
                elif not TL_k:
                    p_SO=1.0
                else:
                    p_SO=0.0  
               
                # if p_SO==1.0:
                #     if C11_T > C12_T + tau_X[1]:
                #         q_SO = 1.0
                #     else:
                #         q_SO = 0.0
                # elif p_SO==0.0:
                #     if C21_T > C22_T + tau_X[1]:
                #         q_SO = 1.0
                #     else:
                #         q_SO = 0.0
                def EQ(q_SO_bot):
                    return p_SO * q_SO_bot * (C11_T) + p_SO  * (1.0 - q_SO_bot) * (C12_T + tau_X[1]) + (1.0 - p_SO) \
                        * q_SO_bot * (C21_T) + (1.0 - p_SO) * (1.0 - q_SO_bot) * (C22_T + tau_X[1])
                x0_q = [0.0]
                bnds_q = [(0.0,1.0)]
                q_sol = minimize(EQ,x0_q,bounds=bnds_q)
                q_SO=q_sol.x

                P_SO.append(p_SO)
                Q_SO.append(q_SO)

            pp=list(map(operator.sub,P_SO,P_NE))
            qq=list(map(operator.sub,Q_SO,Q_NE))

            return sum(x**2 for x in pp)+sum(y**2 for y in qq)

        x0 = [0.0]*2
        bnds = [(0.0,np.inf)]*2
        tau_sol = minimize(SO,x0,bounds=bnds)
        tau_P_min = round(tau_sol.x[0],3) # Round up to 0.1 cents
        tau_R_min = round(tau_sol.x[1],3)

        for i in range(len(MergingVehs)):
            # Get the current state of the vehicle and that of its lag
            MergingState = AKIVehTrackedGetInf(MergingVehs[i])
            LagState = AKIVehTrackedGetInf(LagVehs[i])
            LeadState = AKIVehTrackedGetInf(LeadVehs[i])

            # Calculating the payoffs
            V_M = getSpeedMs(MergingState.CurrentSpeed) # m/s
            V_L = getSpeedMs(LagState.CurrentSpeed)    # m/s
            V_Lead = getSpeedMs(LeadState.CurrentSpeed)    # m/s
            dt = AKIGetSimulationStepTime() # 0.8 seconds
            vmo=vo(getDistanceM(LeadState.xCurrentPos - MergingState.xCurrentPos)) 
            vlo_s=vo(getDistanceM(LeadState.xCurrentPos - LagState.xCurrentPos)) 
            vlo_c=vo(getDistanceM(MergingState.xCurrentPos - LagState.xCurrentPos))

            d_mt= getDistanceM(MergingState.xCurrentPos - LagState.xCurrentPos)
            d_lm= getDistanceM(LeadState.xCurrentPos - MergingState.xCurrentPos)
            d_lt= getDistanceM(LeadState.xCurrentPos - LagState.xCurrentPos)
            dv_lm,dv_mt,dv_lt=V_Lead-V_M,V_M-V_L,V_Lead-V_L

            TTC_11mt,TTC_12mt=calTTC(vlo_s-vmo,d_mt+dt*(vmo-vlo_s)),calTTC(V_L-V_M,d_mt+dt*(V_M-V_L)) 
            TTC_11lm,TTC_12lm=calTTC(vmo-V_Lead,d_lm+dt*(V_Lead-vmo)),calTTC(V_M-V_Lead,d_lm+dt*(V_Lead-V_M))
            TTC_11lt,TTC_12lt=calTTC(vlo_s-V_Lead,d_lt+dt*(V_Lead-vlo_s)),calTTC(V_L-V_Lead,d_lt+dt*(V_Lead-V_L))
            psi_11mt_m, psi_11mt_t=IS(vmo-vlo_s,M_m[i],M_t[i])
            psi_12mt_m, psi_12mt_t=IS(V_M-V_L,M_m[i],M_t[i])
            _, psi_11lm_m=IS(V_Lead-vmo,M_l[i],M_m[i])
            _, psi_12lm_m=IS(dv_lm,M_l[i],M_m[i])
            _, psi_11lt_t=IS(V_Lead-vlo_s,M_l[i],M_t[i]) 
            _, psi_12lt_t=IS(dv_lt,M_l[i],M_t[i])

            if TTC_11mt==0.0 and TTC_11lm==0.0:
                S11_M=phi
                S11_T=phi
            elif TTC_11lm==0.0:
                S11_M=phi
                S11_T=np.exp(-(TTC_11mt**2/(2*R**2)))*psi_11mt_t*phi
            else:        
                S11_M=(np.exp(-(TTC_11mt**2/(2*R**2)))*psi_11mt_m+np.exp(-(TTC_11lm**2/(2*R**2)))*psi_11lm_m)*phi
                S11_T=np.exp(-(TTC_11mt**2/(2*R**2)))*psi_11mt_t*phi

            if TTC_12mt==0.0 and TTC_12lm==0.0:
                S12_M=phi
                S12_T=phi
            elif TTC_12mt==0.0:
                S12_M=phi
                S12_T=np.exp(-(TTC_12mt**2/(2*R**2)))*psi_12mt_t*phi
            else:
                S12_M=(np.exp(-(TTC_12mt**2/(2*R**2)))*psi_12mt_m+np.exp(-(TTC_12lm**2/(2*R**2)))*psi_12lm_m)*phi
                S12_T=np.exp(-(TTC_12mt**2/(2*R**2)))*psi_12mt_t*phi

            if TTC_11lt==0.0:
                S21_T=phi
            else:    
                S21_T=np.exp(-(TTC_11lt**2/(2*R**2)))*psi_11lt_t*phi

            if TTC_12lt==0.0:
                S22_T=phi
            else:
                S22_T=np.exp(-(TTC_12lt**2/(2*R**2)))*psi_12lt_t*phi

            C11_M = (beta[0]+beta[1]*(vmo-V_M)+S11_M)*VOS
            C12_M = (beta[0]+beta[1]*(vmo-V_M)+S12_M)*VOS
            C21_M,C22_M = 0.0,0.0
            C11_T = (beta[2]+beta[3]*(vlo_s-V_L)+S11_T)*VOS
            C12_T = (beta[4]*(vlo_c-V_L)+S12_T)*VOS
            C21_T = (0.0+S21_T)*VOS
            C22_T = (beta[4]*(vlo_c-V_L)+S22_T)*VOS

            if tau_P_min > 0.0 and tau_R_min > 0.0:
                p,q = 0.0,0.0
            elif tau_P_min > 0.0 and tau_R_min == 0.0:
                p = 0.0
                # M = np.array([[C11_M-tau_P_min,C12_M-tau_P_min],[C21_M,C22_M]])
                # T = np.array([[C11_T,C12_T],[C21_T,C22_T]])
                # rpsT = nash.Game(M,T)
                # try:  
                #     solT = rpsT.lemke_howson(initial_dropped_label=0)
                #     q_SO = solT[1][0]
                # except: # to avoid collisions
                #     q_SO = 0.5
                try:
                    # Pure Strategy
                    if (C11_T > C12_T) and (C21_T > C22_T):
                        q = 1.0
                    elif (C11_T < C12_T) and (C21_T < C22_T):
                        q = 0.0
                    # Mixed Strategy
                    else:
                        q = (C22_M - C12_M + tau_P_min) / (C22_M - C12_M + C11_M - C21_M)
                        q = PrLim(q)
                    # Degenerate Cases
                except:
                    q = 0.5 

            elif tau_R_min > 0.0 and tau_P_min == 0.0:
                q = 0.0 
                # M = np.array([[C11_M,C12_M],[C21_M,C22_M]])
                # T = np.array([[C11_T,C12_T+tau_R_min],[C21_T,C22_T+tau_R_min]])
                # rpsM = nash.Game(M,T)
                # try:  
                #     solM = rpsM.lemke_howson(initial_dropped_label=0)
                #     p_SO = solM[0][0]
                # except: # to avoid collisions
                #     p_SO = 0.5   
                try:
                    # Pure Strategy
                    if (C11_M > C21_M) and (C12_M > C22_M):
                        p = 1.0
                    elif (C11_M < C21_M) and (C12_M < C22_M):
                        p = 0.0
                    # Mixed Strategy
                    else:
                        p = (C22_T - C21_T + tau_R_min) / (C22_T - C21_T + C11_T - C12_T)
                        p = PrLim(p)
                    # Degenerate Cases
                except:
                    p = 0.5  

            else:
                # M = np.array([[C11_M,C12_M],[C21_M,C22_M]])
                # T = np.array([[C11_T,C12_T],[C21_T,C22_T]])
                # rpsM = nash.Game(M,T)
                # try:  
                #     solM = rpsM.lemke_howson(initial_dropped_label=0)
                #     p_SO = solM[0][0]
                #     q_SO = solM[1][0]
                # except: # to avoid collisions
                #     p_SO = 0.5
                #     q_SO = 0.5
                try:
                    # Pure Strategy
                    if (C11_M > C21_M) and (C12_M > C22_M):
                        p = 1.0
                    elif (C11_M < C21_M) and (C12_M < C22_M):
                        p = 0.0
                    # Mixed Strategy
                    else:
                        p = (C22_T - C21_T) / (C22_T - C21_T + C11_T - C12_T)
                        p = PrLim(p)
                    # Degenerate Cases
                except:
                    p = 0.5

                try:
                    # Pure Strategy
                    if (C11_T > C12_T) and (C21_T > C22_T):
                        q = 1.0
                    elif (C11_T < C12_T) and (C21_T < C22_T):
                        q = 0.0
                    # Mixed Strategy
                    else:
                        q = (C22_M - C12_M) / (C22_M - C12_M + C11_M - C21_M)
                        q = PrLim(q)
                    # Degenerate Cases
                except:
                    q = 0.5 

            P.append(p)
            Q.append(q)

        print(tau_P_min,tau_R_min)
        tauP.append(tau_P_min)
        tauR.append(tau_R_min)
        print("P=",P)
        print("Q=",Q)                                                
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
    global nbVehs, MergingVehs, LagVehs, LeadVehs, P, Q, file_L, allVehs, ExitVehs,tauP,tauR,\
        LaneOneVehs, LaneTwoVehs, LaneThreeVehs, LaneFourVehs, LaneFiveVehs, LaneSixVehs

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

    # Players make decisions
    if MergingVehs:
        # For each game in the section
        for i in range(len(MergingVehs)):
            # Get the current state of the vehicle and that of its lag
            MergingState = AKIVehTrackedGetInf(MergingVehs[i])
            LagState = AKIVehTrackedGetInf(LagVehs[i])
            LeadState = AKIVehTrackedGetInf(LeadVehs[i])
            
            GT=False
            try:
                if P[i]>0.5:
                    GT=True
                    if MergingState.numberLane==1 and GT:
                        AKIVehTrackedModifyLane(MergingState.idVeh,1)
                    elif MergingState.numberLane==2 and GT:
                        if LagState.numberLane==1:
                            AKIVehTrackedModifyLane(MergingState.idVeh,-1)
                        if LagState.numberLane==3:
                            AKIVehTrackedModifyLane(MergingState.idVeh,1)
                    elif MergingState.numberLane==3 and GT:
                        if LagState.numberLane==2:
                            AKIVehTrackedModifyLane(MergingState.idVeh,-1)
                        if LagState.numberLane==4:
                            AKIVehTrackedModifyLane(MergingState.idVeh,1)
                    elif MergingState.numberLane==4 and GT:
                        if LagState.numberLane==3:
                            AKIVehTrackedModifyLane(MergingState.idVeh,-1)
                        if LagState.numberLane==5:
                            AKIVehTrackedModifyLane(MergingState.idVeh,1)
                    elif MergingState.numberLane==5 and GT:
                        AKIVehTrackedModifyLane(MergingState.idVeh,-1)
                else:                 
                    if not GT:
                        AKIVehTrackedModifyLane(MergingState.idVeh,0)
                        newspeed_m = MergingState.CurrentSpeed
                        AKIVehTrackedModifySpeed(MergingVehs[i],newspeed_m)        
            except: # to avoid collisions
                pass

            try:          
                if Q[i]>0.5: 
                    newspeed_l = min(desiredSpeeds[LagState.idVeh], getSpeedModelUnits(acc * AKIGetSimulationStepTime()) + LagState.CurrentSpeed) # km/h    
                else:
                    newspeed_l = LagState.CurrentSpeed
                AKIVehTrackedModifySpeed(LagState.idVeh,newspeed_l) 
                AKIVehTrackedModifyLane(LagState.idVeh,0)      
            except: # to avoid collisions
                pass
    # For vehicles with no intention to change lanes
    nonVehs=[v for v in allVehs if (v not in MergingVehs) and (v not in LaneSixVehs) and (v not in ExitVehs)]
    if nonVehs:
        # For each game in the section
        for i in range(len(nonVehs)):
            NonState = AKIVehTrackedGetInf(nonVehs[i])
            AKIVehTrackedModifyLane(NonState.idVeh,0)
    # Empty the list for the next tick
    nbVehs=[]
    allVehs=[]
    nonVehs=[]
    MergingVehs=[]
    LagVehs=[]
    LeadVehs=[]
    LaneOneVehs,LaneTwoVehs,LaneThreeVehs,LaneFourVehs,LaneFiveVehs,LaneSixVehs=[],[],[],[],[],[]
    ExitVehs=[]
    tauP=[]
    tauR=[]
    P=[]
    Q=[]
    return 0

def AAPIEnterVehicle(idveh, idsection):
    return 0

def AAPIEnterVehicleSection(idveh, idsection, atime):
    # Set every vehicle that enters the section as tracked to be able to modify their parameters
    if idsection == sectionId[0] or idsection == sectionId[1] or idsection == sectionId[2] or idsection == sectionId[3] or idsection == sectionId[4]:
        AKIVehSetAsTracked(idveh)
        vehicleParameters = AKIVehTrackedGetStaticInf(idveh)
        reactionTimes[idveh] = vehicleParameters.reactionTime
        headwayMin[idveh] = vehicleParameters.headwayMin
        sensitivityFactors[idveh] = vehicleParameters.sensitivityFactor
        maxDesiredSpeed[idveh] = vehicleParameters.maxDesiredSpeed
        sectionParameters = AKIInfNetGetSectionANGInf(idsection)
        desiredSpeeds[idveh] = min(vehicleParameters.maxDesiredSpeed, vehicleParameters.speedAcceptance * sectionParameters.speedLimit)
    return 0

def AAPIExitVehicle(idveh, idsection):
    return 0

def AAPIExitVehicleSection(idveh, idsection, atime):
    # Set every vehicle that exits the section as non-tracked
    if idsection == sectionId[0] or idsection == sectionId[1] or idsection == sectionId[2] or idsection == sectionId[3] or idsection == sectionId[4]:
        AKIVehSetAsNoTracked(idveh)
        del reactionTimes[idveh]
        del headwayMin[idveh]
        del sensitivityFactors[idveh]
        del maxDesiredSpeed[idveh]
        del desiredSpeeds[idveh]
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