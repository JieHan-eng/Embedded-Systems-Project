#ifndef BLUETOOTH_H
#define BLUETOOTH_H
#include "mbed.h"
#include "motorcontrol.h"
#include "speedcontrol.h"
#include "encoder.h"



extern Encoder encoder_left;
extern Encoder encoder_right;

class Bluetooth{                                 
private:                                            
    RawSerial hm10;
    PinName transfer, receive;
    int baudrate, index;
    char buffer;
    char input[64];
    motor& motors;
    PID_control& pid;
    float speed;
    int point_flag, ticker_flag, detacher_flag;
    Ticker display_ticker;

    void set_point_flag() {
        point_flag = 1;
        hm10.printf("Point Flag: %d\n", point_flag);
    }
    void set_ticker_flag() {
        ticker_flag = 1;
        hm10.printf("Ticker Flag: %d\n", ticker_flag);
    }
    void set_detacher_flag() {
        detacher_flag = 1;
        hm10.printf("Detacher Flag: %d\n", detacher_flag);
    }

public:
    Bluetooth(PinName tx, PinName rx, int baud, motor& motor_class, PID_control& pid_class) : 
    transfer(tx), receive(rx), baudrate(baud), hm10(tx, rx, baud), motors(motor_class), pid(pid_class), index(0), speed(0.4), point_flag(0), ticker_flag(0), detacher_flag(0) {
        hm10.attach(callback(this, &Bluetooth::bt_input), Serial::RxIrq); //Attaches function that reads the characters and stores it in an array
        }

//Base bluetooth functions, which are involved in the functions that read and write to the motorcontrol variables
    void bt_functions(void) { 
        //Lists all the functions that the bluetooth class has, and the letter prefix for each of them
        hm10.printf("GENERAL FUNCTIONS\n");
        hm10.printf("y: List all bluetooth functions\n");
        hm10.printf("z: Show syntax of input\n");
        hm10.printf("\nMOTOR CLASS FUNCTIONS\n");
        hm10.printf("a: Read Kp, Ki, and Kd\n");
        hm10.printf("b: Change the value of Kp (float)\n");
        hm10.printf("c: Change the value of Ki (float)\n");
        hm10.printf("d: Change the value of Kd (float)\n");
        hm10.printf("\nPID CONTROL CLASS FUNCTIONS\n");
        hm10.printf("e: Read Kp, Ki, and Kd\n");
        hm10.printf("f: Change the value of Kp (float)\n");
        hm10.printf("g: Change the value of Ki (float)\n");
        hm10.printf("h: Change the value of Kd (float)\n");
        hm10.printf("i: Read Steering Speed\n");
        hm10.printf("j: Change the Steering Speed (float)\n");
        hm10.printf("k: Point Turn\n");
        hm10.printf("l: Emergency Stop\n");
    }
    void bt_input(void) { 
        //Function attached to Serial RX ISR, which reads the characters inputted, enters them into a buffer, and executes the run_command function
        while(hm10.readable()) {
            buffer = hm10.getc();
            
            if(buffer == '\n' || buffer == '\r' || buffer == '/') { //Checks for new line, return carriage key, or forward slash
                input[index] = '\0'; //Null character, to terminate array
                run_command(input, index); //Transfer completed array to run_command to run its respective function
                index = 0;
                input[0] = '\0';
            }
            else {
                input[index] = buffer; //Load character onto input array
                index++;
            }
        }
    }
    void run_command(char command[], int size) {
        //Takes input from bt_input ISR, and then runs a function based on the prefix letter
        if(command[0] == 'y') { //List of bluetooth functions
            bt_functions();
        }
        else if(command[0] == 'z') { //Input syntax help
            hm10.printf("Input commands: (prefix)(value)/\n");
            hm10.printf("Leave no space between the prefix and the value\n");
            hm10.printf("The value can be anything, including decimals (if asked to input a float)\n");
            hm10.printf("Examples: c48.1/, d8/, b1.895/, a/\n");
        }
        else if(command[0] == 'a') { //Read values of Kp, Ki, and Kd
            read_kpid();
        }
        else if(command[0] == 'b') { //Change value of Kp
            change_kp(char_to_float(command, size));
        }
        else if(command[0] == 'c') { //Change value of Ki
            change_ki(char_to_float(command, size));
        }
        else if(command[0] == 'd') { //Change value of Kd
            change_kd(char_to_float(command, size));
        }
        else if(command[0] == 'e') { //Read values of Kp, Ki, and Kd
            s_read_kpid();
        }
        else if(command[0] == 'f') { //Change value of Kp
            s_change_kp(char_to_float(command, size));
        }
        else if(command[0] == 'g') { //Change value of Ki
            s_change_ki(char_to_float(command, size));
        }
        else if(command[0] == 'h') { //Change value of Kd
            s_change_kd(char_to_float(command, size));
        }
        else if(command[0] == 'i') {
            read_speed();
        }
        else if(command[0] == 'j') {
            change_speed(char_to_float(command, size));
        }
        else if(command[0] == 'k'){
            set_point_flag();
        }
        else if(command[0] == 'l'){
            set_detacher_flag();
        }
        else if(command[0] == 'm') {
            set_ticker_flag();
        }
        else if(command[0] == 'n') {
            set_detacher_flag();
        }
        else if(command[0] == 'v') { // Send linear velocity data
            send_velocity();
        }
        else {
            hm10.printf("Invalid function, try again\n");
        }
    }
    
    float char_to_float(char value[], int size) {
        //Function that takes the array of characters just inputted, reads each character and converts them into a float value, decimal included.
        float final_output;
        int i, power, char_value;
        int decimal = 0;
        bool error_flag = 0;

        for(i = 1; i < (size - 1); i++) {  //Loop to check for the position of the decimal point
            if(value[i] == '.') {
                break;
            }
            decimal++;
        }
        power = decimal - size + 1;
        final_output = exp10(48, power);
        for(i = size; i > 0; i--) { //Takes each number and multiplies it by a power of 10, based on the position of the decimal point
            if(value[i] == '.') { //Skip the multiplication process if the decimal point is detected
                continue;
            }
            if((value[i] - '0' > 9 || value[i] - '0' < 0) && value[i] != '\0') { //Error checking, in case an invalid character is inputted
                error_flag = 1;
            }
            char_value = value[i] - '0'; //Subtract char value in ASCII from ASCII value of '0' to return its value as an integer
            final_output = final_output + exp10(char_value, power);
            power++;
        }
        if(error_flag == 1) { //To output a warning in case an unexpected character was inputted
            hm10.printf("Warning: Invalid character detected, this may result in an incorrect output\n");
        }
        return final_output;      
    }

    int char_to_int(char value[], int size) {
        //Function that takes the array of characters just inputted, reads each character and converts them into an int value
        int final_output;
        int i, char_value;
        int power = 0;
        bool error_flag = 0;

        final_output = 0;
        for(i = (size - 1); i > 0; i--) { //Takes each number and multiplies it by a power of 10, based on the position of the decimal point
            if((value[i] - '0' > 9 || value[i] - '0' < 0) && value[i] != '\0') { //Error checking, in case an invalid character is inputted
                error_flag = 1;
            }
            char_value = value[i] - '0'; //Subtract char value in ASCII from ASCII value of '0' to return its value as an integer
            final_output = final_output + exp10(char_value, power);
            power++;
        }
        if(error_flag == 1) { //To output a warning in case an unexpected character was inputted
            hm10.printf("Warning: Invalid character detected, this may result in an incorrect output\n");
        }
        return final_output;
    }

    float exp10(int base, int power) {
        //Function that takes a base multiplies it by 10^(power), used for converting each number in the character array to floats
        float result = base;
        if(power > 0) { //Loop for positive exponents
            for(int i = 0; i < power; i++) { //Multiply by 10, based on power
                result = result * 10;
            }
        }
        else if(power < 0) { //Loop for negative exponents
            for(int i = 0; i > power; i--) { //Divide by 10, based on power
                result = result / 10;
            }
        }
        else {
            result = base;
        }
        return result;
    }
    
    //Header specific functions, that affect the other classes, and change/read variables
    //Motor Class Functions
    void read_kpid() { //Read values of Kp, Ki, and Kd
        hm10.printf("Kp: %f\n", motors.check_kp());
        hm10.printf("Ki: %f\n", motors.check_ki());
        hm10.printf("Kd: %f\n", motors.check_kd());
    }
    float change_kp(float kp) { //Change value of Kp, showing old and new values
        hm10.printf("Old Kp Value: %f\n", motors.check_kp());
        motors.edit_kp(kp);
        hm10.printf("New Kp Value: %f\n", motors.check_kp());
    }
    float change_ki(float ki) { //Change value of Ki, showing old and new values
        hm10.printf("Old Ki Value: %f\n", motors.check_ki());
        motors.edit_ki(ki);
        hm10.printf("New Ki Value: %f\n", motors.check_ki());
    }
    float change_kd(float kd) { //Change value of Kd, showing old and new values
        hm10.printf("Old Kd Value: %f\n", motors.check_kd());
        motors.edit_kd(kd);
        hm10.printf("New Kd Value: %f\n", motors.check_kd());
    }

    //PID Control Class Functions
    void s_read_kpid() { //Read values of Kp, Ki, and Kd
        hm10.printf("Kp: %f\n", pid.check_kp());
        hm10.printf("Ki: %f\n", pid.check_ki());
        hm10.printf("Kd: %f\n", pid.check_kd());
    }
    float s_change_kp(float kp) { //Change value of Kp, showing old and new values
        hm10.printf("Old Kp Value: %f\n", pid.check_kp());
        pid.edit_kp(kp);
        hm10.printf("New Kp Value: %f\n", pid.check_kp());
    }
    float s_change_ki(float ki) { //Change value of Ki, showing old and new values
        hm10.printf("Old Ki Value: %f\n", pid.check_ki());
        pid.edit_ki(ki);
        hm10.printf("New Ki Value: %f\n", pid.check_ki());
    }
    float s_change_kd(float kd) { //Change value of Kd, showing old and new values
        hm10.printf("Old Kd Value: %f\n", pid.check_kd());
        pid.edit_kd(kd);
        hm10.printf("New Kd Value: %f\n", pid.check_kd());
    }
    void read_speed() { //Read speed value inputted into motor steering function, initialised at 0.2
        hm10.printf("Speed: %f\n", speed);
    }
    float change_speed(float new_speed) { //Change value of speed
        hm10.printf("Old Speed: %f\n", speed);
        speed = new_speed;
        hm10.printf("New Speed: %f\n", speed);
    }
   
    float return_speed() { //Function used as input for steering function in main.cpp
        return speed;
    }
    int point_turn(){
        return point_flag;
    }
    int* getPointTurnPtr() {
        return &point_flag;
    }//return the point flag
    int attach_ticker(){
        return ticker_flag;
    }
    int detach_ticker(){
        return detacher_flag;
    }
    void reset_point(){
        point_flag = 0;
        hm10.printf("Point Flag: %d\n", point_flag);
    }
    void reset_ticker_flag(){
        ticker_flag = 0;
        hm10.printf("Ticker Flag: %d\n", ticker_flag);
    }
    void reset_detacher_flag(){
        detacher_flag = 0;
        hm10.printf("Detacher Flag: %d\n", ticker_flag);
    }
    void emergency_stop(void) {
        reset_point();
        change_speed(0);
        hm10.printf("EMERGENCY STOP\n");
    }
    void print(float value){
        hm10.printf("Sensor value: %2.2f\n", value);
    }
    void send_velocity() {
        float leftSpeed = encoder_left.getLinearVelocity();
        float rightSpeed = encoder_right.getLinearVelocity();
        hm10.printf("Left Speed: %2.2f, Right Speed: %2.2f\n", leftSpeed, rightSpeed);
    }
};
#endif