%% Sensitivity tests for different values of VOT and D
clear all; close all; clc;
VOT=transpose((1:1:30)); D=(1000:1000:30000); vc=22; ve=33; psi=8.872*10^(3);
VSL=psi*D.*VOT/(vc*ve);
% Plot 
imagesc(VSL);
cbh=colorbar();
xlabel('VOT ($/hour)');
ylabel('Distance (km)');
set(gca,'YDir','normal'); 
set(gca,'ColorScale','log')
set(cbh,'YTick',[10^5,10^6,10^7])
set(gca, 'Xticklabel', [10,20,30]);
set(gca, 'Yticklabel', [5,10,15,20,25,30]);
set(findall(gcf,'-property','FontSize'),'FontSize',20) 
ax1 = axes('Position',[0.80 0.11 0.03 1.45],'Visible','off');
axes(ax1)
c= text(.025,0.6,'VSL ($)','FontSize',17);