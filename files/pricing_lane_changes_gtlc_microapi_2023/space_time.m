clc;clear all;close all;
%% Single Time-Space Plot 
t=0:9;
cov=100;                                                                      % road coverage (10% 30% 70% 100%)
s(1,:)=-75:15:60;
for i=1:99
    s(i+1,:)=s(i,:)+15;
end
v_id=randperm(100,cov);
v_pid=v_id(randi(length(v_id)));
s_refl=s(v_pid,:)-100; s_refh=s(v_pid,:)+100;
plot(t,s_refl,'--','color','b','linewidth',4);
hold on;
plot(t,s_refh,'--','color','b','linewidth',4);
t2 = [t, fliplr(t)];
range=[s_refl,fliplr(s_refh)];
fill(t2,range,'g');
for j=1:length(v_id)
    if v_pid ~= v_id(j)
        p1(j)=plot(t,s(v_id(j),:),'--','color','k','linewidth',1.5);
    else
        p2=plot(t,s(v_pid,:),'color','k','linewidth',2.5); 
    end
    hold on;
end
hold off;
lgd=legend([p2 p1(1)],'AV probe(s)','Normal vehicles','location','bestoutside');
lgd.FontSize=40;
xlabel('Time t','FontSize',40)
ylabel('Space x','FontSize',40)
set(gca,'xtick',[])
set(gca,'ytick',[])
%% Multiple Time-Space Plot
clc;clear all;close all;
t=0:9;
cov=20;                                                                      % road coverage
num_p=5;                                                                     % the number of probes
s(1,:)=-75:15:60;
for i=1:99
    s(i+1,:)=s(i,:)+15;
end
v_id=randperm(100,cov);
v_pid=v_id(randperm(length(v_id),num_p));
for k=1:length(v_pid)
    s_refl(k,:)=s(v_pid(k),:)-100; s_refh(k,:)=s(v_pid(k),:)+100;    
    for j=1:length(v_id)
        if v_pid ~= v_id(j)
            p1(j)=plot(t,s(v_id(j),:),'--','color','k','linewidth',1.5);
        else
            p2(k)=plot(t,s(v_pid(k),:),'color','k','linewidth',2.5);
            p_ref=plot(t,s_refl(k,:),'--',t,s_refh(k,:),'--','color','b','linewidth',4);
        end
        hold on;
    end
end
% for l=1:length(v_pid)
%     sup_1(l)=find(s_refl(l,1)>=s_refl(:,1) & s_refl(l,1)<=s_refh(:,1));      
%     sup_2(l)=find(s_refh(l,1)>=s_refl(:,1) & s_refh(l,1)<=s_refh(:,1));
%     if sup_1(l)~=l && sup_1(l)==l
%         t3 = [t, fliplr(t)];
%         range_1=[s_refl(sup_1(l),:),fliplr(s_refl(l,:))];
%         range_2=[s_refl(l,:),fliplr(s_refh(sup_1(l),:))];
%         range_3=[s_refh(sup_1(l),:),fliplr(s_refh(l,:))];
%         fill(t3,range_1,'g');
%         fill(t3,range_2,'color',[0,128,0]);
%         fill(t3,range_3,'g');
%         hold on;
%     elseif sup_1(l)==l && sup_1(l)~=l
%         t4 = [t, fliplr(t)];
%         range_1=[s_refl(l,:),fliplr(s_refl(sup_2(l),:))];
%         range_2=[s_refl(sup_2(l),:),fliplr(s_refh(l,:))];
%         range_3=[s_refh(l,:),fliplr(s_refh(sup_2(l),:))];
%         fill(t4,range_1,'g');
%         fill(t4,range_2,'color',[0,128,0]);
%         fill(t4,range_3,'g');
%         hold on;
%     else    
%         t5 = [t, fliplr(t)];
%         range=[s_refl(l,:),fliplr(s_refh(l,:))];
%         fill(t5,range,'g');
%         hold on;
%     end
% end    
lgd=legend([p2(1) p1(1)],'AV probe(s)','Normal vehicles','location','bestoutside');
lgd.FontSize=40;
xlabel('Time t','FontSize',40)
ylabel('Space x','FontSize',40)
set(gca,'xtick',[])
set(gca,'ytick',[])

%% Single Time-Space Plot with opposite observation
clc;clear all;close all;
t=0:9;
cov=10;                                                                     % road coverage
s(1,:)=-75:15:60;
s_op(1,:)=100:-15:-35;  
for i=1:99
    s(i+1,:)=s(i,:)+15;
    s_op(i+1,:)=s_op(i,:)+15;
end
v_id=randperm(100,cov);
v_pid=v_id(randi(length(v_id)));
s_refl=s(v_pid,:)-100; s_refh=s(v_pid,:)+100;
plot(t,s_refl,'--','color','g','linewidth',2.5);
hold on;
plot(t,s_refh,'--','color','g','linewidth',2.5);
t2 = [t, fliplr(t)];
range=[s_refl,fliplr(s_refh)];
fill(t2,range,'g');
for j=1:length(v_id)
    if v_pid ~= v_id(j)
        p1(j)=plot(t,s(v_id(j),:),'--','color','b','linewidth',2.5);
        p3=plot(t,s_op(v_id(j),:),'--','color','r','linewidth',2.5);
    else
        p2=plot(t,s(v_pid,:),'color','k','linewidth',2.5); 
    end
    hold on;
end  
hold off;
lgd=legend([p2 p1(1) p3(1)],'AV probe(s)','Normal vehicles in same direction',...
    'Normal vehicles in opposite direction','location','bestoutside');
lgd.FontSize=30;
xlabel('Time t','FontSize',40)
ylabel('Space x','FontSize',40)
set(gca,'xtick',[])
set(gca,'ytick',[])