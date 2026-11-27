/*----------------------------------------------------------------------------*/
/* Copyright (c) Kauai Labs 2015. All Rights Reserved.                        */
/*                                                                            */
/* Created in support of Team 2465 (Kauaibots).  Go Purple Wave!              */
/*                                                                            */
/* Open Source Software - may be modified and shared by FRC teams. Any        */
/* modifications to this code must be accompanied by the \License.txt file    */ 
/* in the root directory of the project.                                      */
/*----------------------------------------------------------------------------*/
/* This code is based upon source code from Joe Ross, FRC Team 330 Beachbotics */
/* Source:  https://github.com/Beachbot330/Beachbot2016Java/blob/master/src/
 * org/usfirst/frc330/subsystems/Chassis.java#L310
 */
package com.studica.frc;

/*
 * 2027 port notes (changes from the Kauai Labs original):
 *  - Rollover counting now happens on every sample in nextAngle(), not lazily in getAngle().
 *    The original lost a rollover if getAngle() wasn't called at least once per 180 degrees
 *    of rotation.
 *  - getRate() now returns degrees/second. The original returned degrees per sample and
 *    wrapped incorrectly across +/-180.
 */
class ContinuousAngleTracker {

    private boolean fFirstUse;
    private double gyro_prevVal;
    private int ctrRollOver;
    private double continuous_angle;
    private double rate_dps;
    private double last_sample_time;
    double angleAdjust;

    public ContinuousAngleTracker() {
        init();
        angleAdjust = 0.0;
    }

    public synchronized void init() {
        gyro_prevVal = 0.0;
        ctrRollOver = 0;
        fFirstUse = true;
        continuous_angle = 0.0;
        rate_dps = 0.0;
        last_sample_time = 0.0;
    }

    public void nextAngle(float newAngle) {
        double now = System.nanoTime() / 1e9;
        synchronized (this) {
            double prev_continuous = continuous_angle;
            if (!fFirstUse) {
                double difference = newAngle - gyro_prevVal;
                if (difference < -180.0) {
                    ctrRollOver++;
                } else if (difference > 180.0) {
                    ctrRollOver--;
                }
            }
            gyro_prevVal = newAngle;
            continuous_angle = newAngle + (360.0 * ctrRollOver);
            if (!fFirstUse) {
                double dt = now - last_sample_time;
                if (dt > 0.0) {
                    rate_dps = (continuous_angle - prev_continuous) / dt;
                }
            }
            fFirstUse = false;
            last_sample_time = now;
        }
    }

    public void reset() {
        init();
    }

    public synchronized double getAngle() {
        return continuous_angle + angleAdjust;
    }

    public void setAngleAdjustment(double adjustment) {
        angleAdjust = adjustment;
    }

    public double getAngleAdjustment() {
        return angleAdjust;
    }

    /** Rate of change of the continuous yaw angle, in degrees/second (navX convention, CW+). */
    public synchronized double getRate() {
        return rate_dps;
    }
}
