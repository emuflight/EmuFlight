/*
 * This file is part of EmuFlight. It is derived from Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

static FAST_CODE void GYRO_FILTER_FUNCTION_NAME(gyroSensor_t *gyroSensor) {
#ifndef USE_GYRO_IMUF9001
    // kalman_update() (the only other writer of DEBUG_KALMAN slots 1-3) never runs on IMUF9001,
    // so this slot must stay unset there too instead of leaking real data next to permanent zeros.
    DEBUG_SET(DEBUG_KALMAN, 0, gyroSensor->gyroDev.gyroADC[X] * gyroSensor->gyroDev.scale); //Gyro input
#endif
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        GYRO_FILTER_DEBUG_SET(DEBUG_GYRO_RAW, axis, gyroSensor->gyroDev.gyroADCRaw[axis] * gyroSensor->gyroDev.scale);
        // scale gyro output to degrees per second
#ifdef USE_GYRO_IMUF9001
        float gyroADCf = gyroSensor->gyroDev.gyroADCf[axis];
#else
        float gyroADCf = gyroSensor->gyroDev.gyroADC[axis] * gyroSensor->gyroDev.scale;
#endif
        // DEBUG_GYRO_SCALED records the unfiltered, scaled gyro output
        GYRO_FILTER_DEBUG_SET(DEBUG_GYRO_SCALED, axis, lrintf(gyroADCf));

#ifndef USE_GYRO_IMUF9001
        gyroADCf = kalman_update(gyroADCf, axis);
#endif

        // apply software lowpass filters (skipped on IMUF9001: coprocessor already applies its own onboard lowpass)
#ifndef USE_GYRO_IMUF9001
#ifdef USE_GYRO_LPF2
        gyroADCf = gyroSensor->lowpass2FilterApplyFn((filter_t *)&gyroSensor->lowpass2Filter[axis], gyroADCf);
#endif
        gyroADCf = gyroSensor->lowpassFilterApplyFn((filter_t *)&gyroSensor->lowpassFilter[axis], gyroADCf);
#endif
        gyroADCf = gyroSensor->notchFilter1ApplyFn((filter_t *)&gyroSensor->notchFilter1[axis], gyroADCf);
        gyroADCf = gyroSensor->notchFilter2ApplyFn((filter_t *)&gyroSensor->notchFilter2[axis], gyroADCf);
#ifdef USE_GYRO_DATA_ANALYSE
        if (isDynamicFilterActive()) {
          if (axis == X) {
              GYRO_FILTER_DEBUG_SET(DEBUG_FFT, 0, lrintf(gyroADCf));
              GYRO_FILTER_DEBUG_SET(DEBUG_FFT_FREQ, 3, lrintf(gyroADCf));
          }

          gyroDataAnalysePush(&gyroSensor->gyroAnalyseState, axis, gyroADCf);
          for (int p = 0; p < gyroConfig()->dyn_notch_count; p++) {
              gyroADCf = gyroSensor->notchFilterDynApplyFn((filter_t *)&gyroSensor->gyroAnalyseState.notchFilterDyn[axis][p], gyroADCf);
          }
            if (axis == X) {
                GYRO_FILTER_DEBUG_SET(DEBUG_FFT, 1, lrintf(gyroADCf)); // store data after dynamic notch
            }
        }
#endif

#ifndef USE_GYRO_IMUF9001
        update_kalman_covariance(gyroADCf, axis);
#endif
#ifdef USE_SMITH_PREDICTOR
        gyroADCf = applySmithPredictor(&gyroSensor->smithPredictor[axis], gyroADCf);
#endif

#ifdef USE_GYRO_IMUF9001
        // DEBUG_GYRO_FILTERED records the scaled, filtered, after all software filtering has been applied.
        GYRO_FILTER_DEBUG_SET(DEBUG_GYRO_FILTERED, axis, lrintf(gyroADCf));
#else //USE_GYRO_IMUF9001
        // DEBUG_GYRO_FILTERED records the scaled, filtered, after all software filtering has been applied.
        GYRO_FILTER_DEBUG_SET(DEBUG_GYRO_FILTERED, axis, lrintf(gyroSensor->gyroDev.gyroADCf[axis]));
#endif //USE_GYRO_IMUF9001
        gyroSensor->gyroDev.gyroADCf[axis] = gyroADCf;
    }
}
