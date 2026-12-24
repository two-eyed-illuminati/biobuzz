package org.firstinspires.ftc.teamcode.utils.helpers;

import java.util.function.Predicate;

public class BinarySearch {
    public static double binarySearch(double lowerBound, double upperBound, Predicate<Double> condition) {
        return binarySearch(lowerBound, upperBound, condition, 1e-2);
    }

    public static double binarySearch(double lowerBound, double upperBound, Predicate<Double> condition, double tolerance) {
        double left = lowerBound;
        double right = upperBound;

        do{
            double mid = (left + right) / 2.0;
            if (condition.test(mid)) {
                right = mid;
            } else {
                left = mid;
            }
        }
        while (Math.abs(right - left) > tolerance);

        return (left + right) / 2.0;
    }
}
