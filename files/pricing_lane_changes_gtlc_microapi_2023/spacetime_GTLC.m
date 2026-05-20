% Plot density contour plots of each lane

%% Data input (Run Once)
clear all; close all; clc;
file_WPh=xlsread('GEH.xlsx');
file_GOh=xlsread('GEHGO.xlsx');
file_SOh=xlsread('GEHSO.xlsx');
file_WPm=xlsread('DetectorData(withoutPh).xlsx');
file_GOm=xlsread('DetectorData(withGOh).xlsx');
file_SOm=xlsread('DetectorData(withSOh).xlsx');
file_WPl=xlsread('DetectorData(withoutPm).xlsx');
file_GOl=xlsread('DetectorData(withGOm).xlsx');
file_SOl=xlsread('DetectorData(withSOm).xlsx');

warmup_time=150; % delete ticks for warming up
% file_WP=transpose(unique(file_WP(warmup_time:end,2:end),'rows','stable'));
% file_GO=transpose(unique(file_GO(warmup_time:end,2:end),'rows','stable'));
% file_SO=transpose(unique(file_SO(warmup_time:end,2:end),'rows','stable'));
file_WPm=flipud(transpose(unique(file_WPm(warmup_time:end,2:end),'rows','stable')));
file_GOm=flipud(transpose(unique(file_GOm(warmup_time:end,2:end),'rows','stable')));
file_SOm=flipud(transpose(unique(file_SOm(warmup_time:end,2:end),'rows','stable')));
file_WPl=flipud(transpose(unique(file_WPl(warmup_time:end,2:end),'rows','stable')));
file_GOl=flipud(transpose(unique(file_GOl(warmup_time:end,2:end),'rows','stable')));
file_SOl=flipud(transpose(unique(file_SOl(warmup_time:end,2:end),'rows','stable')));

save lf_withoutP.mat file_WPl
save lf_GO.mat file_GOl
save lf_SO.mat file_SOl
save mf_withoutP.mat file_WPm
save mf_GO.mat file_GOm
save mf_SO.mat file_SOm
save hf_withoutP.mat file_WPh
save hf_GO.mat file_GOh
save hf_SO.mat file_SOh

%% Plot
% K=(1/100)*ones(10);
filenameL0_WP=matfile('lf_withoutP.mat');
denLzero_WP=filenameL0_WP.file_WPl;
% denLone_WP=conv2(denLone_WP,K,'same');
filenameL0_GO=matfile('lf_GO.mat');
denLzero_GO=filenameL0_GO.file_GOl;
% denLone_GO=conv2(denLone_GO,K,'same');
filenameL0_SO=matfile('lf_SO.mat');
denLzero_SO=filenameL0_SO.file_SOl;
% denLone_SO=conv2(denLone_SO,K,'same');
filenameL1_WP=matfile('mf_withoutP.mat');
denLone_WP=filenameL1_WP.file_WPm;
% denLone_WP=conv2(denLone_WP,K,'same');
filenameL1_GO=matfile('mf_GO.mat');
denLone_GO=filenameL1_GO.file_GOm;
% denLone_GO=conv2(denLone_GO,K,'same');
filenameL1_SO=matfile('mf_SO.mat');
denLone_SO=filenameL1_SO.file_SOm;
% denLone_SO=conv2(denLone_SO,K,'same');
filenameL2_WP=matfile('hf_withoutP.mat');
denLtwo_WP=flipud(filenameL2_WP.file_WPh);
% denLtwo_WP=conv2(denLtwo_WP,K,'same');
filenameL2_GO=matfile('hf_GO.mat');
denLtwo_GO=flipud(filenameL2_GO.file_GOh);
% denLtwo_GO=conv2(denLtwo_GO,K,'same');
filenameL2_SO=matfile('hf_SO.mat');
denLtwo_SO=flipud(filenameL2_SO.file_SOh);
% denLtwo_SO=conv2(denLtwo_SO,K,'same');

% colorbar limits
denColorbarLimit = [0,100];

% Plot density contours
figure;

% 1,000 withoutP
subplot(3,3,1);
% imagesc(denLone_WP,denColorbarLimit);
contourf(denLzero_WP);
caxis([0 100])
title('Low demand (W/O pricing)');
xlabel('Time (min)');
ylabel('Location (m)');
set(gca,'YDir','normal'); 
set(gca, 'Position', [0.10,0.76,0.20,0.20]);
set(gca, 'Xticklabel', [10,20,30,40]);
set(gca, 'Yticklabel', [200,400,600]);

% 2,000 withoutP
subplot(3,3,2);
% imagesc(denLone_WP,denColorbarLimit);
contourf(denLone_WP);
caxis([0 100])
title('Medium demand (W/O pricing)');
xlabel('Time (min)');
ylabel('Location (m)');
set(gca,'YDir','normal'); 
set(gca, 'Position', [0.38,0.76,0.20,0.20]);
set(gca, 'Xticklabel', [10,20,30,40]);
set(gca, 'Yticklabel', [200,400,600]);

% 3,000 withoutP
subplot(3,3,3);
contourf(denLtwo_WP);
caxis([0 100])
title('High demand (W/O pricing)');
xlabel('Time (min)');
ylabel('Location (m)');
set(gca,'YDir','normal');
set(gca, 'Position', [0.66,0.76,0.20,0.20]);
set(gca, 'Xticklabel', [10,20,30,40]);
set(gca, 'Yticklabel', [200,400,600]);

% 1,000 withGO
subplot(3,3,4);
contourf(denLzero_GO);
caxis([0 100])
title('Low demand (LO pricing)');
xlabel('Time (min)');
ylabel('Location (m)');
set(gca,'YDir','normal');
set(gca, 'Position', [0.10,0.42,0.20,0.20]);
set(gca, 'Xticklabel', [10,20,30,40]);
set(gca, 'Yticklabel', [200,400,600]);

% 2,000 withGO
subplot(3,3,5);
contourf(denLone_GO);
caxis([0 100])
title('Medium demand (LO pricing)');
xlabel('Time (min)');
ylabel('Location (m)');
set(gca,'YDir','normal');
set(gca, 'Position', [0.38,0.42,0.20,0.20]);
set(gca, 'Xticklabel', [10,20,30,40]);
set(gca, 'Yticklabel', [200,400,600]);

% 3,000 withGO
subplot(3,3,6);
contourf(denLtwo_GO);
caxis([0 100])
title('High demand (LO pricing)');
xlabel('Time (min)');
ylabel('Location (m)');
set(gca,'YDir','normal');
set(gca, 'Position', [0.66,0.42,0.20,0.20]);
set(gca, 'Xticklabel', [10,20,30,40]);
set(gca, 'Yticklabel', [200,400,600]);

% 1,000 withSO
subplot(3,3,7);
contourf(denLzero_SO);
caxis([0 100])
title('Low demand (GO pricing)');
xlabel('Time (min)');
ylabel('Location (m)');
set(gca,'YDir','normal');
set(gca, 'Position', [0.10,0.08,0.20,0.20]);
set(gca, 'Xticklabel', [10,20,30,40]);
set(gca, 'Yticklabel', [200,400,600]);

% 2,000 withSO
subplot(3,3,8);
contourf(denLone_SO);
caxis([0 100])
title('Medium demand (GO pricing)');
xlabel('Time (min)');
ylabel('Location (m)');
set(gca,'YDir','normal');
set(gca, 'Position', [0.38,0.08,0.20,0.20]);
set(gca, 'Xticklabel', [10,20,30,40]);
set(gca, 'Yticklabel', [200,400,600]);

% 3,000 withSO
subplot(3,3,9);
contourf(denLtwo_SO);
caxis([0 100])
title('High demand (GO pricing)');
xlabel('Time (min)');
ylabel('Location (m)');
set(gca,'YDir','normal');
set(gca, 'Position', [0.66,0.08,0.20,0.20]);
set(gca, 'Xticklabel', [10,20,30,40]);
set(gca, 'Yticklabel', [200,400,600]);

% Big colourbar on the right
cbh=colorbar;
%cbh.TickLabels=num2cell(0:20:100);
set(cbh, 'Position', [0.90 0.08 0.03 0.86]);

% Make text on axes bigger
set(findobj(gcf,'type','axes'),'FontSize',18);

% Use different colormap scheme
colormap parula
% Add label to colorbar
ax1 = axes('Position',[0.97 0.12 0.01 0.76],'Visible','off');
axes(ax1)
c= text(.025,0.6,'Speed (km/h)','FontSize',18);
set(c,'Rotation',270);