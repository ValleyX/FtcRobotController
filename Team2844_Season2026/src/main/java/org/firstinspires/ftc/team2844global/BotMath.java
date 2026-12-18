package org.firstinspires.ftc.team2844global;

import java.util.ArrayList;
import java.util.Comparator;

public class BotMath {
    /**Converts 0 to 360 into -180 to 180*/
    public static double normalizeDegrees(double degrees){
        double temp = degrees;
        while (temp>180) temp-=360;
        while (temp<-180) temp+=360;
        return temp;
    }

    /**Converts 0 to 2PI into -PI to PI*/
    public static double normalizeRadians(double radians){
        double temp = radians;
        while (temp>Math.PI) temp-= 2*Math.PI;
        while (temp<-Math.PI) temp+= 2*Math.PI;
        return temp;
    }

    public static double getMedian(ArrayList<Double> list){
        ArrayList<Double> returnList = new ArrayList<>(list);
        returnList.sort(Comparator.comparingDouble(Double::doubleValue));
        return returnList.get(list.size()/2);
    }

    public static double getAverage(ArrayList<Double> list){
        ArrayList<Double> returnList = new ArrayList<>(list);
        double sum = 0.0;
        for (int i =0; i < returnList.size(); i++){
            sum += returnList.get(i);
        }
        return sum/(double)returnList.size();
    }
}
