library(ggplot2)
library(reshape2)
library(dplyr)
library(plyr)

setwd("E:/Rcode")

# GO plot 
pricingvalue <- read.csv(file = 'SOpricing.csv')
colnames(pricingvalue)[1] <- "Time"
pricingvalue <- melt(pricingvalue, 
                     measure.vars = c("Penalty","Reward"),
                     variable.name = "Type",
                     value.name = "Value") 

mu <- ddply(pricingvalue, "Type", summarise, grp.mean=mean(Value))

brks=c(seq(0,0.7,by=0.1))
brks_label=c(seq(0,0.6,by=0.1))
lbls=c(as.character(seq(0,0.5,by=0.1)),"0.6+")

ggplot(pricingvalue,aes(x=Value, y=stat(count)/sum(count), fill=Type)) +
  geom_histogram(breaks=brks,alpha=0.7)+
  facet_wrap(~Type)+
  xlab("Value ($)") + ylab("Percentage")+
  theme_classic()+theme(text = element_text(size=20),legend.position = 'none')+
  scale_x_continuous(breaks = brks_label,labels=lbls)+
  scale_y_continuous(labels = c("0.0"="0%","0.05"="5%","0.10"="10%","0.15"="15%","0.20"="20%"))

# LO plot
pricingvalue <- read.csv(file = 'GOpricing.csv')
colnames(pricingvalue)[1] <- "Time"
pricingvalue <- melt(pricingvalue, 
                     measure.vars = c("Penalty","Reward"),
                     variable.name = "Type",
                     value.name = "Value") 
pricingvalue <- pricingvalue %>%
  filter(Value!=0)

mu <- ddply(pricingvalue, "Type", summarise, grp.mean=mean(Value))

brks=c(seq(0,1.2,by=0.2))
brks_label=c(seq(0,1.0,by=0.2))
lbls=c(as.character(seq(0,0.8,by=0.2)),"1.0+")

ggplot(pricingvalue,aes(x=Value, y=stat(count)/sum(count), fill=Type)) +
  geom_histogram(breaks=brks,alpha=0.7)+
  facet_wrap(~Type)+
  xlab("Value ($)") + ylab("Percentage")+
  theme_classic()+theme(text = element_text(size=20),legend.position = 'none')+
  scale_x_continuous(breaks = brks_label,labels=lbls)+
  scale_y_continuous(labels = c("0.0"="0%","0.1"="10%","0.2"="20%","0.3"="30%","0.4"="40%"))

#+geom_vline(data = mu, mapping = aes(xintercept = grp.mean),
#color=c("#fb746c","#04bcc4"),linetype="dashed",size=0.4)+

# GO_multiple plot

pricingvalue <- read.csv(file = 'GOpricing_multi.csv')
colnames(pricingvalue)[1] <- "Time"
pricingvalue <- melt(pricingvalue, 
                     measure.vars = c("GO_Penalty","GO_Reward"),
                     variable.name = "Pricing_type",
                     value.name = "Value") 


ggplot(data=pricingvalue,aes(x=Time, y=Value, group=Pricing_type)) +
  geom_point()+
  scale_color_viridis(discrete = TRUE, option = "D")+
  xlab("Time (seconds)") + ylab("Value ($)")+
  theme_classic(base_size=20)