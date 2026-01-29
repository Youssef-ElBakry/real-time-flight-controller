#include <stdio.h>

#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "math.h"
#include "stdlib.h"

/*ToDo:
 - Change sleep time. Likely no sleep time only interupt when change detected
 - Dynamically allocate sensor offset.
 - Change offset code so im not changing the same variable like 6 times in one go. (Make one operation)
 - Make reading values a function if its used more than twice
 - Fix boiler plate to be one function in the main program instead of a block of bs
*/

/*NOTES:
 - Gyro reads in degrees per second on each axis
 - Accelerometer reads in gravitational forces on each axis
*/
//----------------------------------------------------
//                  Variable Declerations
//----------------------------------------------------
//I2C settings
static const i2c_port_t i2c_port = 0; //Let the system choose the port
static const gpio_num_t i2c_sda_pin = 21; //Data pin
static const gpio_num_t i2c_scl_pin = 22; //Clock pin
static const uint8_t i2c_glitch_ignore_cnt = 7; //Standard number 
static const uint16_t MPU6500_I2C_ADDR = 0x68; 
static const uint32_t MPU6500_scl_speed = 1000000; //100kHz

//Calibration Variables

static float gyroXoffset = -152; //Pre tested averages
static float gyroYoffset = -205;
static float gyroZoffset = 121;
static float gravityUnit;

//static const uint32_t sleep_time_ms = 500; //CHANGE LATER


static float currentXAngle;
static int lastReadTime;
static float currentAngleArr[3];
//----------------------------------------------------
//                  Function Declerations
//----------------------------------------------------

void gyroConversion(float gyroArr[3]);
void accConversion(float accArr[3]);
void currentAngle(float angularVelocity[3]);
float gravityVector(float accArr[3]);

//----------------------------------------------------
//                  Running logic
//----------------------------------------------------

void app_main() {

    //----------------------------------------------------
    //                  Boiler plate
    //----------------------------------------------------
    esp_err_t esp_ret;
    i2c_master_bus_handle_t i2c_bus;
    i2c_master_dev_handle_t MPU6500_dev;

    uint8_t data[14];
    uint8_t startingReg = 0x3b;
    

    i2c_master_bus_config_t bus_config = {
        .i2c_port = i2c_port,
        .sda_io_num = i2c_sda_pin,
        .scl_io_num = i2c_scl_pin,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt  = i2c_glitch_ignore_cnt,
        .flags.enable_internal_pullup = true,
        //^ Probably dont need this i think board has pullups
    };

    esp_ret = i2c_new_master_bus(&bus_config, &i2c_bus);
    if(esp_ret != ESP_OK){
        printf("Error initialising i2c new master bus \n");
        abort();
    }

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_7,
        .device_address = MPU6500_I2C_ADDR,
        .scl_speed_hz = MPU6500_scl_speed,
    };

    esp_ret = i2c_master_bus_add_device(i2c_bus, &dev_config, &MPU6500_dev);
    if(esp_ret != ESP_OK){
        printf("Failed to initialise I2C device \n");
        abort();
    }

    //----------------------------------------------------
    //                  IMU Sensor Calibration
    //----------------------------------------------------
    const int calibrationCount = 1000;
    int calibrationIncrement = 0;
    float accumulatedXGyro = 0;
    float accumulatedYGyro = 0;
    float accumulatedZGyro = 0;
    float accumulatedXAcc = 0;
    float accumulatedYAcc = 0;
    float accumulatedZAcc = 0;
    float accXAvg = 0;
    float accYAvg = 0;
    float accZAvg = 0;
    while(calibrationIncrement < calibrationCount){
        esp_ret = i2c_master_transmit_receive(MPU6500_dev, &startingReg, 1, data, 14, -1);
        if(esp_ret != ESP_OK){
            printf("Error; Failed to read IMU \n");
            continue;
        }
        //Read values from buffer
        int16_t xAcc = ((int16_t)data[0] << 8) | data[1];
        int16_t yAcc = ((int16_t)data[2] << 8) | data[3];
        int16_t zAcc = ((int16_t)data[4] << 8) | data[5];
        int16_t xGyro = ((int16_t)data[8] << 8) | data[9];
        int16_t yGyro = ((int16_t)data[10] << 8) | data[11];
        int16_t zGyro = ((int16_t)data[12] << 8) | data[13];
        //Accumulate variable values over x amount of repetitions. Runs before main loop
        accumulatedXGyro += (float)xGyro;
        accumulatedYGyro += (float)yGyro;
        accumulatedZGyro += (float)zGyro;
        accumulatedXAcc += (float)xAcc;
        accumulatedYAcc += (float)yAcc;
        accumulatedZAcc += (float)zAcc;
        calibrationIncrement++;
    }

    //Set Gyro offset using average of accumulated gyro valuesw
    gyroXoffset = accumulatedXGyro/calibrationCount;
    gyroYoffset = accumulatedYGyro/calibrationCount;
    gyroZoffset = accumulatedZGyro/calibrationCount;
    //Find accelerometer averages
    accXAvg = accumulatedXAcc/calibrationCount;
    accYAvg = accumulatedYAcc/calibrationCount;
    accZAvg = accumulatedZAcc/calibrationCount;
    float avgAccArr[] = {accXAvg, accYAvg, accZAvg};
    gravityUnit =  1/gravityVector(avgAccArr);

    int stableAccLength = 0;

    //----------------------------------------------------
    //                  Superloop
    //----------------------------------------------------
    while (1){
        esp_ret = i2c_master_transmit_receive(MPU6500_dev, &startingReg, 1, data, 14, -1);
        if(esp_ret != ESP_OK){
            printf("Error; Failed to read IMU \n");
            continue;
        }

        //----------------------------------------------------
        //                  IMU Sensor Reading
        //----------------------------------------------------
        int16_t xAcc = ((int16_t)data[0] << 8) | data[1];
        int16_t yAcc = ((int16_t)data[2] << 8) | data[3];
        int16_t zAcc = ((int16_t)data[4] << 8) | data[5];
        int16_t temperature = ((int16_t)data[6] << 8) | data[7];
        float temp = temperature/340.00+36.53;
        int16_t xGyro = ((int16_t)data[8] << 8) | data[9];
        int16_t yGyro = ((int16_t)data[10] << 8) | data[11];
        int16_t zGyro = ((int16_t)data[12] << 8) | data[13];
        //Convert gyro values to floats for adjustment into usable values
        float gyroArr[3] = {(float)xGyro, (float)yGyro, (float)zGyro};
        float accArr[3] = {(float)xAcc, (float)yAcc, (float)zAcc};
        gyroConversion(gyroArr);
        accConversion(accArr);
        currentAngle(gyroArr);

        float totalGrav = gravityVector(accArr);
        double roundGrav = (round(totalGrav * 5))/5; //Round gravity to the nearest 0.1
        if(roundGrav == 1){
            stableAccLength++;
        }
        else{
            stableAccLength = 0;
            printf("Reset, Grav total is: %f, %f, %f \n", totalGrav, gravityUnit, gravityVector(accArr));
        }
        //If drone hasnt moved in 100 runs of this code, assume its not moving
        if(stableAccLength == 100){
            int xAngle = accArr[0] * 90;
            printf("x axis angle is %d \n", xAngle);
            stableAccLength = 0;
        }
        /*
        printf("X Accelerometer: %f  | Y Accelerometer: %f  |Z Accelerometer: %f  \n", accArr[0], accArr[1], accArr[2]);
        printf("Total gravity: %f \n", totalGrav);
        printf("Temp: %f \n", temp);
        printf("X Angle: %f \n", currentAngleArr[0]);
        */
        //printf("X Angle: %f | Y Angle: %f | Z Angle: %f \n", currentAngleArr[0], currentAngleArr[1], currentAngleArr[2]);
    }
}

//----------------------------------------------------
//                  Functions
//----------------------------------------------------

void gyroConversion(float gyroArr[3]){
    gyroArr[0] = (gyroArr[0] - gyroXoffset) / 131;
    gyroArr [1] = (gyroArr [1] - gyroYoffset) / 131;
    gyroArr [2] = (gyroArr [2] - gyroZoffset) / 131;
    return;
}

void accConversion(float accArr[3]){
    accArr[0] = accArr[0] * gravityUnit;
    accArr[1] = accArr[1] * gravityUnit;
    accArr[2] = accArr[2] * gravityUnit;
    return;
}


void currentAngle(float angularVelocity[3]){
    float timeSinceRead =  esp_timer_get_time() - lastReadTime;
    lastReadTime = esp_timer_get_time();
    timeSinceRead = timeSinceRead / 1000000; //convert time to seconds
    currentAngleArr[0] = currentAngleArr[0] + angularVelocity[0] * timeSinceRead;
    currentAngleArr[1] = currentAngleArr[1] + angularVelocity[1] * timeSinceRead;
    currentAngleArr[2] = currentAngleArr[2] + angularVelocity[2] * timeSinceRead;
}

float gravityVector(float accArr[3]){
    float gravityUnit =  sqrt(sqrt(pow(accArr[0], 2) + pow(accArr[1],2)) + pow(accArr[2],2));//Gravity vector from x,y,z
    return gravityUnit;
}