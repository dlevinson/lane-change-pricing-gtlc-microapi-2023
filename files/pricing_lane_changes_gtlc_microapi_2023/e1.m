%% Model calibration (GT-based LC model)
clear all; close all; clc;
load trainUS101.mat trainingSet_US101
load trainI80.mat trainingSet_I80
%beta_initial =[-1981.07263274751,532.517793053527,-8575.16653598174,-2272.06064879828,1671.37912788299,-770.589286903038,2.10401387418567];
beta_initial =[0,0,0,0,0,0,2.0];
beta_lb =[-Inf,-Inf,-Inf,-Inf,-Inf,-Inf,1.5];
beta_ub =[Inf,Inf,Inf,Inf,Inf,0,2.5];
options = optimoptions('fmincon','Display','off',...
    'Algorithm','sqp');
problem_US101 = createOptimProblem('fmincon',...
    'objective',@(beta)sol_cal(beta,trainingSet_US101),'x0',beta_initial,...
    'lb',beta_lb,'ub',beta_ub,'options',options); 
problem_I80 = createOptimProblem('fmincon',...
    'objective',@(beta)sol_cal(beta,trainingSet_I80),'x0',beta_initial,...
    'lb',beta_lb,'ub',beta_ub,'options',options);
gs = GlobalSearch('Display','iter');

rng(6666,'twister') % for reproducibility
[parameters_US101,sqr_error_US101] = run(gs,problem_US101);
[parameters_I80,sqr_error_I80] = run(gs,problem_I80);
RMSE_US101=sqrt(1/length(trainingSet_US101)*sqr_error_US101);
RMSE_I80=sqrt(1/length(trainingSet_I80)*sqr_error_I80);
MAE_US101=MAE_cal(parameters_US101,trainingSet_US101);
MAE_I80=MAE_cal(parameters_I80,trainingSet_I80);
%% Obtain confidence interval
beta_initial =[0,0,0,0,0,0,2.0];
problemU.options = options; problemI.options = options;
problemU.solver = 'fminunc'; problemI.solver = 'fminunc';
problemU.objective = @(beta)sol_cal(beta,trainingSet_US101);
problemI.objective = @(beta)sol_cal(beta,trainingSet_I80);
problemU.x0 = beta_initial; problemI.x0 = beta_initial;
% para_US101=@(beta)fmincon(problemU);para_I80=@(beta)fmincon(problemI);
%% Model validation (GT-based LC model)
rng(6666,'twister') 
load testUS101.mat testSet_US101
load testI80.mat testSet_I80

num_LC_US101=size(testSet_US101(testSet_US101(:,16)==1,:),1); num_LC_I80=size(testSet_I80(testSet_I80(:,16)==1,:),1);
num_S_US101=size(testSet_US101(testSet_US101(:,16)==0,:),1); num_S_I80=size(testSet_I80(testSet_I80(:,16)==0,:),1);
num_NY_US101=size(testSet_US101(testSet_US101(:,17)==1,:),1); num_NY_I80=size(testSet_I80(testSet_I80(:,17)==1,:),1);
num_Y_US101=size(testSet_US101(testSet_US101(:,17)==0,:),1); num_Y_I80=size(testSet_I80(testSet_I80(:,17)==0,:),1);

[Nash_US101_LC,Nash_US101_Y]=sol_val(parameters_US101,testSet_US101); 
[Nash_I80_LC,Nash_I80_Y]=sol_val(parameters_I80,testSet_I80);  

comparison_LC_US101=[testSet_US101(:,16),Nash_US101_LC]; comparison_Y_US101=[testSet_US101(:,17),Nash_US101_Y];
comparison_LC_I80=[testSet_I80(:,16),Nash_I80_LC]; comparison_Y_I80=[testSet_I80(:,17),Nash_I80_Y];

LC_US101=size(comparison_LC_US101(comparison_LC_US101(:,1)==1 & comparison_LC_US101(:,2)==1),1);  
S_US101=size(comparison_LC_US101(comparison_LC_US101(:,1)==0 & comparison_LC_US101(:,2)==0),1); 
NY_US101=size(comparison_Y_US101(comparison_Y_US101(:,1)==1 & comparison_Y_US101(:,2)==1),1);  
Y_US101=size(comparison_Y_US101(comparison_Y_US101(:,1)==0 & comparison_Y_US101(:,2)==0),1); 
Acc_LC_U=LC_US101/num_LC_US101; Acc_S_U=S_US101/num_S_US101; 
Acc_NY_U=NY_US101/num_NY_US101; Acc_Y_U=Y_US101/num_Y_US101; ACC_U=[Acc_LC_U,Acc_S_U,Acc_NY_U,Acc_Y_U];

LC_I80=size(comparison_LC_I80(comparison_LC_I80(:,1)==1 & comparison_LC_I80(:,2)==1),1);  
S_I80=size(comparison_LC_I80(comparison_LC_I80(:,1)==0 & comparison_LC_I80(:,2)==0),1); 
NY_I80=size(comparison_Y_I80(comparison_Y_I80(:,1)==1 & comparison_Y_I80(:,2)==1),1);  
Y_I80=size(comparison_Y_I80(comparison_Y_I80(:,1)==0 & comparison_Y_I80(:,2)==0),1); 
Acc_LC_I=LC_I80/num_LC_I80; Acc_S_I=S_I80/num_S_I80; 
Acc_NY_I=NY_I80/num_NY_I80; Acc_Y_I=Y_I80/num_Y_I80; ACC_I=[Acc_LC_I,Acc_S_I,Acc_NY_I,Acc_Y_I];
%% Extract information
clear all; close all; clc;
load game_D_US101.mat game_D_US101;
load game_D_I80.mat game_D_I80;
load game_S_US101.mat game_S_US101;
load game_S_I80.mat game_S_I80;
load YNY_US101.mat YNY_US101
load YNY_I80.mat YNY_I80
load YNYY_US101.mat YNYY_US101
load YNYY_I80.mat YNYY_I80

game_cond_US101=[];game_cond_I80=[];
    
    for i =1:length(game_D_US101)
        v1=game_D_US101(i,4);
        v2=game_D_US101(i,5);
        v0=game_D_US101(i,6);
        L1=game_D_US101(i,12);
        L2=game_D_US101(i,13);
        L0=game_D_US101(i,14);
        d_mt=game_D_US101(i,7)-L1;
        d_lm=game_D_US101(i,8)-L0;
        a1=game_D_US101(i,9);
        a2=game_D_US101(i,10);
        a0=game_D_US101(i,11);
        w1=game_D_US101(i,12)*game_D_US101(i,15);
        w2=game_D_US101(i,13)*game_D_US101(i,16);
        w0=game_D_US101(i,14)*game_D_US101(i,17);
        LC=1; Y=YNY_US101(i);
        t=game_D_US101(i,19);
        vmo=game_D_US101(i,20); vlo_s=game_D_US101(i,21); vlo_c=game_D_US101(i,22);
        game_cond_US101=[game_cond_US101; v1,v2,v0,d_mt,d_lm,L1,L2,L0,w1,w2,...
            w0,t,a1,a2,a0,LC,Y,vmo,vlo_s,vlo_c];
    end
    for j =1:length(game_S_US101)
        v1=game_S_US101(j,4);
        v2=game_S_US101(j,5);
        v0=game_S_US101(j,6);
        L1=game_S_US101(j,12);
        L2=game_S_US101(j,13);
        L0=game_S_US101(j,14);
        d_mt=game_S_US101(j,7)-L1;
        d_lm=game_S_US101(j,8)-L0;
        a1=game_S_US101(j,9);
        a2=game_S_US101(j,10);
        a0=game_S_US101(j,11);
        w1=game_S_US101(j,12)*game_S_US101(j,15);
        w2=game_S_US101(j,13)*game_S_US101(j,16);
        w0=game_S_US101(j,14)*game_S_US101(j,17);
        LC=0; Y=YNYY_US101(j);
        t=game_S_US101(j,19);
        vmo=game_S_US101(i,20); vlo_s=game_S_US101(i,21); vlo_c=game_S_US101(i,22);      
        game_cond_US101=[game_cond_US101; v1,v2,v0,d_mt,d_lm,L1,L2,L0,w1,w2,...
            w0,t,a1,a2,a0,LC,Y,vmo,vlo_s,vlo_c];
    end
    for i =1:length(game_D_I80)
        v1=game_D_I80(i,4);
        v2=game_D_I80(i,5);
        v0=game_D_I80(i,6);
        L1=game_D_I80(i,12);
        L2=game_D_I80(i,13);
        L0=game_D_I80(i,14);        
        d_mt=game_D_I80(i,7)-L1;
        d_lm=game_D_I80(i,8)-L0;
        a1=game_D_I80(i,9);
        a2=game_D_I80(i,10);
        a0=game_D_I80(i,11);
        w1=game_D_I80(i,12)*game_D_I80(i,15);
        w2=game_D_I80(i,13)*game_D_I80(i,16);
        w0=game_D_I80(i,14)*game_D_I80(i,17);
        LC=1; Y=YNY_I80(i);
        t=game_D_I80(i,19);
        vmo=game_D_I80(i,20); vlo_s=game_D_I80(i,21); vlo_c=game_D_I80(i,22);
        game_cond_I80=[game_cond_I80; v1,v2,v0,d_mt,d_lm,L1,L2,L0,w1,w2,w0,...
            t,a1,a2,a0,LC,Y,vmo,vlo_s,vlo_c];
    end
    for j =1:length(game_S_I80)
        v1=game_S_I80(j,4);
        v2=game_S_I80(j,5);
        v0=game_S_I80(j,6);
        L1=game_S_I80(j,12);
        L2=game_S_I80(j,13);
        L0=game_S_I80(j,14);        
        d_mt=game_S_I80(j,7)-L1;
        d_lm=game_S_I80(j,8)-L0;
        a1=game_S_I80(j,9);
        a2=game_S_I80(j,10);
        a0=game_S_I80(j,11);
        w1=game_S_I80(j,12)*game_S_I80(j,15);
        w2=game_S_I80(j,13)*game_S_I80(j,16);
        w0=game_S_I80(j,14)*game_S_I80(j,17);
        LC=0; Y=YNYY_I80(j);
        t=game_S_I80(j,19);
        vmo=game_S_I80(i,20); vlo_s=game_S_I80(i,21); vlo_c=game_S_I80(i,22);       
        game_cond_I80=[game_cond_I80; v1,v2,v0,d_mt,d_lm,L1,L2,L0,w1,w2,w0,...
            t,a1,a2,a0,LC,Y,vmo,vlo_s,vlo_c];
    end
%% Split the dataset
rng(6666,'twister') % for the reproducibility
Indices_US101=randperm(length(game_cond_US101));
Indices_I80=randperm(length(game_cond_I80));
p=0.7;
trainingSet_US101=game_cond_US101(Indices_US101(1:round(0.7*length(game_cond_US101))),:);
testSet_US101=game_cond_US101(Indices_US101(round(0.7*length(game_cond_US101))+1:end),:);
trainingSet_I80=game_cond_I80(Indices_I80(1:round(0.7*length(game_cond_I80))),:);
testSet_I80=game_cond_I80(Indices_I80(round(0.7*length(game_cond_I80))+1:end),:);

save trainUS101.mat trainingSet_US101
save trainI80.mat trainingSet_I80
save testUS101.mat testSet_US101
save testI80.mat testSet_I80
%% Calibration with training datasets
% Game theory based LC
function opt=sol_cal(beta,trainingSet) 
    Nash_cali_UD=[]; Nash_cali_UY=[];
    for i =1:length(trainingSet)
        v1=trainingSet(i,1);
        v2=trainingSet(i,2);
        v0=trainingSet(i,3);
        d_mt=trainingSet(i,4);
        d_lm=trainingSet(i,5);
        L_m=trainingSet(i,6);
        L_t=trainingSet(i,7);
        L_lead=trainingSet(i,8);
        w1=trainingSet(i,9);
        w2=trainingSet(i,10);
        w0=trainingSet(i,11);
        vmo=trainingSet(i,18); vlo_s=trainingSet(i,19); vlo_c=trainingSet(i,20);
        [pLC,qLC]=Nash(beta,v1,v2,v0,d_mt,d_lm,L_m,L_t,L_lead,w1,w2,w0,...
            vmo,vlo_s,vlo_c);
        Nash_cali_UD=[Nash_cali_UD;pLC];
        Nash_cali_UY=[Nash_cali_UY;qLC];
    end
        
    opt_LC=(Nash_cali_UD-trainingSet(:,16));
    opt_Y=(Nash_cali_UY-trainingSet(:,17)); 
    S=[];
        
    for a=1:length(trainingSet)
        if opt_LC(a)==0 && opt_Y(a)==0
            S(a)=0;
        else
            S(a)=1;
        end    
    end
    opt=0.5*sum(S.^2);
%     opt=sqrt(1/length(trainingSet)*(0.5*(sum(opt_LC.^2)+sum(opt_Y.^2))));
end
%% Validation with testing datasets
% Game theory based LC
function [Nash_valid_LC,Nash_valid_Y]=sol_val(beta,testSet)         
    Nash_valid_LC=[]; Nash_valid_Y=[];
    for i =1:length(testSet)   
        v1=testSet(i,1);
        v2=testSet(i,2);
        v0=testSet(i,3);
        d_mt=testSet(i,4);
        d_lm=testSet(i,5);
        L_m=testSet(i,6);
        L_t=testSet(i,7);
        L_lead=testSet(i,8);
        w1=testSet(i,9);
        w2=testSet(i,10);
        w0=testSet(i,11);
        vmo=testSet(i,18); vlo_s=testSet(i,19); vlo_c=testSet(i,20);
        [pLC,qLC]=Nash(beta,v1,v2,v0,d_mt,d_lm,L_m,L_t,L_lead,w1,w2,w0,...
            vmo,vlo_s,vlo_c);
        Nash_valid_LC=[Nash_valid_LC;pLC];
        Nash_valid_Y=[Nash_valid_Y;qLC];
    end
end
%% MAE
function error=MAE_cal(beta,trainingSet) 
    Nash_cali_UD=[]; Nash_cali_UY=[];
    for i =1:length(trainingSet)
        v1=trainingSet(i,1);
        v2=trainingSet(i,2);
        v0=trainingSet(i,3);
        d_mt=trainingSet(i,4);
        d_lm=trainingSet(i,5);
        L_m=trainingSet(i,6);
        L_t=trainingSet(i,7);
        L_lead=trainingSet(i,8);
        w1=trainingSet(i,9);
        w2=trainingSet(i,10);
        w0=trainingSet(i,11);
        vmo=trainingSet(i,18); vlo_s=trainingSet(i,19); vlo_c=trainingSet(i,20);
        [pLC,qLC]=Nash(beta,v1,v2,v0,d_mt,d_lm,L_m,L_t,L_lead,w1,w2,w0,...
            vmo,vlo_s,vlo_c);
        Nash_cali_UD=[Nash_cali_UD;pLC];
        Nash_cali_UY=[Nash_cali_UY;qLC];
    end
        
    opt_LC=(Nash_cali_UD-trainingSet(:,16));
    opt_Y=(Nash_cali_UY-trainingSet(:,17));
    S=[];
        
    for a=1:length(trainingSet)
        if opt_LC(a)==0 && opt_Y(a)==0
            S(a)=0;
        else
            S(a)=1;
        end    
    end
        
    error=1/length(trainingSet)*0.5*sumabs(S);
end
%% Nash Equilibrium
function [p_NE,q_NE] = Nash(beta,v1,v2,v0,d_mt,d_lm,L1,L2,L0,w1,w2,w0,...
    vmo,vlo_s,vlo_c)
    weight_den=201; dt=1;
    W1=weight_den*L1*w1; W2=weight_den*L2*w2; W0=weight_den*L0*w0;
    d_lt=d_mt+d_lm; phi=beta(6);R=beta(7);
    TTC_11mt=calTTC(vlo_c-vmo,d_mt+dt*(vmo-vlo_c)); TTC_12mt=calTTC(v2-vmo,d_mt+dt*(vmo-v2)); 
    TTC_11lm=calTTC(vmo-v0,d_lm+dt*(v0-vmo)); TTC_12lm=calTTC(v1-v0,d_lm+dt*(v0-v1));
    TTC_11lt=calTTC(vlo_s-v0,d_lt+dt*(v0-vlo_s)); TTC_12lt=calTTC(v2-v0,d_lt+dt*(v0-v2));
    [psi_11mt_m,psi_11mt_t]=IS(vmo-vlo_c,W1,W2); 
    [psi_12mt_m,psi_12mt_t]=IS(vmo-v2,W1,W2);
    [~,psi_11lm_m]=IS(v0-vmo,W0,W1); [~,psi_12lm_m]=IS(v0-v1,W0,W1);
    [~,psi_11lt_t]=IS(v0-vlo_s,W0,W2); [~,psi_12lt_t]=IS(v0-v2,W0,W2);
    if TTC_11mt==0 && TTC_11lm==0
        S11_M=phi;
        S11_T=phi;
    else    
        S11_M=(exp(-(TTC_11mt.^2/(2*R.^2)))*psi_11mt_m+exp(-(TTC_11lm.^2/(2*R.^2)))*psi_11lm_m)*phi;
        S11_T=exp(-(TTC_11mt.^2/(2*R.^2)))*psi_11mt_t*phi;
    end
    if TTC_12mt==0 && TTC_12lm==0
        S12_M=phi;
        S12_T=phi;
    else    
        S12_M=(exp(-(TTC_12mt.^2/(2*R.^2)))*psi_12mt_m+exp(-(TTC_12lm.^2/(2*R.^2)))*psi_12lm_m)*phi;
        S12_T=exp(-(TTC_12mt.^2/(2*R.^2)))*psi_12mt_t*phi;
    end
    if TTC_11lt==0
        S21_T=phi;
    else    
        S21_T=exp(-(TTC_11lt.^2/(2*R.^2)))*psi_11lt_t*phi;
    end 
    if TTC_12lt==0
        S22_T=phi;
    else
        S22_T=exp(-(TTC_12lt.^2/(2*R.^2)))*psi_12lt_t*phi;
    end
    C11_M = beta(1)+beta(2)*(vmo-v1)+S11_M;
    C12_M = beta(1)+beta(2)*(vmo-v1)+S12_M;
    C21_M = 0;
    C22_M = 0;
    C11_T = beta(3)+beta(4)*(vlo_s-v2)+S11_T;
    C12_T = beta(5)*(vlo_c-v2)+S12_T;
    C21_T = S21_T;
    C22_T = beta(5)*(vlo_c-v2)+S22_T;

    M=[C11_M,C12_M;C21_M,C22_M]; T=[C11_T,C12_T;C21_T,C22_T];
    nashEqbm=LemkeHowson(M, T);
    p_NE=nashEqbm{1}(1); q_NE=nashEqbm{2}(1);
end
%% Calculate injury severity probabilities
function [psi_1,psi_2]=IS(dv,W1,W2)
    thc1=-2.70; thc2=-0.95; thc3=0.67; thc4=1.56; thc5=2.53; wlc=5.69*10^(-8);
    dv1=-W2*dv/(W1+W2); dv2=W1*dv/(W1+W2);
    WL1=0.5*(W1/W2)^(-0.8+1)/(1+(W1/W2)^(-0.8))*(W1+W2)*dv1^2;
    WL2=0.5*(W2/W1)^(-0.8+1)/(1+(W2/W1)^(-0.8))*(W1+W2)*dv2^2;
    ps11=1/(1+exp(-thc1+wlc*WL1)); ps12=1/(1+exp(-thc2+wlc*WL1))-ps11; ps13=1/(1+exp(-thc3+wlc*WL1))-ps11-ps12;
    ps14=1/(1+exp(-thc4+wlc*WL1))-ps11-ps12-ps13; ps15=1/(1+exp(-thc5+wlc*WL1))-ps11-ps12-ps13-ps14;
    ps16=1-1/(1+exp(-thc5+wlc*WL1));
    ps21=1/(1+exp(-thc1+wlc*WL2)); ps22=1/(1+exp(-thc2+wlc*WL2))-ps21; ps23=1/(1+exp(-thc3+wlc*WL2))-ps21-ps22;
    ps24=1/(1+exp(-thc4+wlc*WL2))-ps21-ps22-ps23; ps25=1/(1+exp(-thc5+wlc*WL2))-ps21-ps22-ps23-ps24;
    ps26=1-1/(1+exp(-thc5+wlc*WL2));
    ps1=[ps11 ps12 ps13 ps14 ps15 ps16]; ps2=[ps21 ps22 ps23 ps24 ps25 ps26];
    [psmax1,MAIS1]=max(ps1); [psmax2,MAIS2]=max(ps2);
    psi_1=IC(MAIS1,psmax1); psi_2=IC(MAIS2,psmax2);
%     psi_1=IC(ps1); psi_2=IC(ps2);
end
%% Different injury severity categories
function psi=IC(MAIS,psmax)
        if MAIS==1
            psi=psmax*0.003;
        elseif MAIS==2   
            psi=psmax*0.047;
        elseif MAIS==3  
            psi=psmax*0.105;
        elseif MAIS==4  
            psi=psmax*0.266;
        elseif MAIS==5
            psi=psmax*0.593;
        elseif MAIS==6
            psi=psmax;
        end
end
% function psi=IC(ps)
%     psi=ps(1)*0.003+ps(2)*0.047+ps(3)*0.105+ps(4)*0.266+ps(5)*0.593+ps(6);
% end
%% Time-to-collision
function TTC=calTTC(dv,d)
    TTC=d/dv;
    if d<0 || TTC<4
        TTC=0;
    else    
        if TTC<=0
            TTC=Inf;
        end    
    end
end