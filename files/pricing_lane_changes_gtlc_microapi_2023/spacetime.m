% Plot density contour plots of each lane

%% Data input (Run Once)
clear all; close all;
file_L1=xlsread('TrajectoryData.xlsx', 'Lane1');
file_L2=xlsread('TrajectoryData.xlsx', 'Lane2');

ticks_L1=unique(file_L1(:,1));
ticks_L2=unique(file_L2(:,1));
[~,Freq_L1]=mode(file_L1(:,1));

[~,Freq_L2]=mode(file_L2(:,1));
LaneOne=zeros(length(ticks_L1),Freq_L1);
LaneTwo=zeros(length(ticks_L2),Freq_L2);

for i=225:length(ticks_L1) % after 3 mins warm-up time
     [row1,~]=find(file_L1(:,1)==ticks_L1(i));
     dummy_L1=ticks_L1(i,1);
     for j=1:length(row1)
        dummy_L1=[dummy_L1, file_L1(row1(j), 4)];
     end
     LaneOne(i,1:length(dummy_L1)) = dummy_L1;
end
 
for m=225:length(ticks_L2)
    [row2,~]=find(file_L2(:,1)==ticks_L2(m));
    dummy_L2=ticks_L2(m,1);
    for n=1:length(row2)
        dummy_L2=[dummy_L2, file_L2(row2(n), 4)];
    end
    LaneTwo(m,1:length(dummy_L2)) = dummy_L2;
end

LaneOne(225:end,1)=LaneOne(225:end,1)*0.8/60-3; % Unit: min
LaneTwo(225:end,1)=LaneTwo(225:end,1)*0.8/60-3;

LaneOne(:,2:end)=LaneOne(:,2:end)/100; % Unit: km
LaneTwo(:,2:end)=LaneTwo(:,2:end)/100;

LaneOne(1:224,:)=[];
LaneTwo(1:224,:)=[];

save Lane1.mat LaneOne
save Lane2.mat LaneTwo

%% Plot

filenameL1=matfile('Lane1.mat');
filenameL2=matfile('Lane2.mat');
denLone=filenameL1.LaneOne;
denLtwo=filenameL2.LaneTwo;

% Plot density contours
figure;

% LaneOne
subplot(2,2,1);
imagesc(denLone);
title('Lane 1');
xlabel('Time (min)');
ylabel('Location (m)');
set(gca,'YDir','normal');
set(gca, 'Position', [0.06,0.61,0.36,0.34]);
set(gca, 'Xticklabel', [5,10,15,20,25,30]);
set(gca, 'Yticklabel', [1500, 3000, 4500, 6000]);

% LaneTwo
subplot(2,2,2);
imagesc(denLtwo);
title('Lane 2');
xlabel('Time (min)');
ylabel('Location (m)');
set(gca,'YDir','normal');
set(gca, 'Position', [0.50,0.61,0.36,0.34]);
set(gca, 'Xticklabel', [5,10,15,20,25,30]);
set(gca, 'Yticklabel', [1500, 3000, 4500, 6000]);

% Big colourbar on the right
set(colorbar, 'Position', [.91 .1 .03 .85]);

% Make text on axes bigger
set(findobj(gcf,'type','axes'),'FontSize',12);

% Use different colormap scheme
colormap jet

% Add label to colorbar
ax1 = axes('Position',[0 0 39 0.7],'Visible','off');
axes(ax1)
c= text(.025,0.6,'Density (veh/km)','FontSize',12);
set(c,'Rotation',90);