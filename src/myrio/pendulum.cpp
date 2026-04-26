#include "IPendulum.hpp" // for IPendulum 
#include "Iir.h"         // for filters


//=============================================================================
// PENDULUM
//=============================================================================

using namespace mahi::util;

/// Your pendulum implementation inherits from IPendulum.

class MyPendulum : public IPendulum {
private:

public:
    /// Constructor. Called when we make our MyPendulum instance in main().
    MyPendulum(double sample_freq_): sample_freq(sample_freq_) {      
        ///// IF YOU NEED TO DO ANY SETUP FOR VARIABLES, THAT GOES HERE /////

        ///// END SETUP /////
    }

    /// Part 1: Implement control with Midori potentiometer position feedback.
    double control_midori(double t, double midori_volts) override {
        // Define position and velocity gains
        static double K_p = 7.8;
        static double K_d = 0.498;
        // Calculate sampling period
        static double T = 1/sample_freq;
        // Calculate coefficients for control equation
        static double A = (K_p + (2*K_d)/T);
        static double B = (K_p - (2*K_d)/T);
        // Initialize filter for Midori data
        static Butterworth in_filter(2, hertz(10), hertz(sample_freq));
        // Initialize variables to hold current and past positions and controls
        static double volts = 0;
        static double radians = 0;
        static double radians_last = 0;
        static double control = 0;
        static double control_last = 0;
        // Filter Midori data
        volts = in_filter.update(midori_volts);
        // Plot filtered position signal
        plot("Filtered Position", volts);
        // Convert Midori signal (degrees) to radians
        radians = (volts/180)*PI;
        // Compute desired control (current) using digital control equation
        control = A*radians+B*radians_last-control_last;
        // Convert to command voltage using servo amp gain
        double command_voltage =  control/0.6;
        // Propagate current position and control to past variables
        radians_last = radians;
        control_last = control;
        return clamp(command_voltage,10.0);
    }

    /// Part 2: Implement control with encoder position feedback.
    double control_encoder(double t, int counts) override {

        // This function should compute an amplifier command voltage given the
        // current controller time in seconds and encoder position in counts. 

        // See tips in the wiki for static variables
        static int counts_last = 0.0;

        // See tips in the wiki for filtering 
        static Butterworth my_filter(2, hertz(4), hertz(sample_freq));
        double counts_filtered = my_filter.update(counts);

        // See tips in the wiki for plotting
        double my_var = sin(2*PI*0.5*t);
        plot("My Variable 1", my_var); 

        // See tips in the wiki for static variables
        counts_last = counts;

        double command_voltage = 0;
        return command_voltage;
    }

public:
    double sample_freq;       // our samplerate in Hz
    
    ///// YOU CAN PUT VARIABLES HERE TO KEEP BETWEEN SAMPLES /////
    /////   BUT STATIC VARIABLES WILL PROBABLY WORK INSTEAD  /////


    ///// END VARIABLES ///// 
};

//=============================================================================
// MAIN
//=============================================================================

// main is the entry point for the program; everything starts here
int main(int argc, char const *argv[]) {    

    ////// ADJUST YOUR SAMPLE RATE HERE //////
    // Don't increase past 2 kHz here
    Frequency sample_rate = hertz(500);
    //////  DON'T TOUCH ANYTHING ELSE  ///////

    // create an instance of your pendulum
    MyPendulum pend(sample_rate.as_hertz());
    // run the pendulum at 1 kHz (don't increase past 2 kHz)
    pend.run(sample_rate);
    // return 0 for success
    return 0;
}