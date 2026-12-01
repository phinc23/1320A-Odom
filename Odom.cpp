#include "1320A/Odometry/Odom.hpp"

//A constant of pi for math functions down to the 20th decimal for accuracy

namespace Odom{
    //Variables are doubles for increased precision with our dataset. doubles > floats > int in memory

    //We divide the tracking wheel diameter in half to find the radius d/2 = r
    double trackingWheelRad = 1.375; //Ex. diameter = 4" 4"/2 = 2" radius

    //The following code is relative to the field where the field is a cartesian plane
    
    double angleStartPos = M_PI; //The starting angle of the bot relative to the field

    double xStartPos = 0.0; //Starting X coordinate 
    double yStartPos = 0.0; //Starting Y coordinate


    //Radius of tracking wheels from tracking center
    double leftTrackingRad = 1.75; //Distance from left tracking wheel to tracking center
    double rightTrackingRad = 1.75; //Distance from right tracking wheel to tracking center
    double strafeTrackingRad = 2.125; //Distance from strafe (lateral) tracking wheel to tracking center

    // -------------------------------------------------------------------------------------------------------

    //Position of tracking wheels
    double leftTrackPos = 0.0; //Value of left tracking wheel. Updated while looping.
    double rightTrackPos = 0.0; //Value of right tracking wheel. Updated while looping.
    double strafeTrackPos = 0.0; //Value of strafe tracking wheel. Updated while looping.

    //Last position of the tracking wheels in the loop
    double prevLPos = 0.0; //Last postion of left tracking wheel
    double prevRPos = 0.0; //Last postion of right tracking wheel
    double prevSPos = 0.0; //Last postion of strafe tracking wheel

    // --------------------------------------------------------------------------------------------------------

    //Distance traveled by each wheel during the loop. Delta means "change in". Delta distance is the "change in distance".
    double deltaDistL = 0.0; //Distance traveled by left tracking wheel per loop
    double deltaDistR = 0.0; //Distance traveled by right tracking wheel per loop
    double deltaDistS = 0.0; //Distance traveled by stafe tracking wheel per loop

    //Total distance traveled over program duration. 
    //The tare value is the numerical difference between Gross Weight and Net Weight.
    double totalDeltaDistL = 0.0; 
    double totalDeltaDistR = 0.0;

    // --------- Angle Variables (In radians) --------- //

    //Current angle of the robot. This value is in radians for easier calculations.
    //Relative is always in proportion to a whole. Absolute is the total of all existence.
    double currentAbsoluteOrientation = angleStartPos; //Hence the absolute oreintation is in context of starting posistion on the field
    //Previous angle of the robot during each loop
    double prevOreintation = angleStartPos; //previous angle of the robot in radians

    //The change in angle or theta for each loop. Also in radians for ease of calculation.
    double deltaTheta = 0.0; //Delta theta = Δθ = Change in a measured angle

    //The average angle of the robot during the arc. Personal note below.
    /* 
        --Personal Note of Understanding--

        Delta theta is the change from one value to another. 
        To average a dataset you take the summation of the values and divide it by
        the number of values in the dataset. Ex. average of {1, 3, 2} = 1 + 3 + 2
        = 6 and 6 will be divided by 3 to equate to an average value of 2. So we 
        take the intial and final values and divide them by 2 as there is 2 values.
    
    */
    double averageOreintationDuringArc = currentAbsoluteOrientation + (deltaTheta / 2); //Average θ = inital angle + (change in angle)/2 

    //Change in X and Y postion or from one point to another. Local means belonging to said object. Ex. Robots local coordinates.
    double deltaLocalX = 0.0; //Change in the local (robots) X position
    double deltaLocalY = 0.0; //Change in the local (robots) Y position

    //The change in position on a global scale factoring the start offsets
    double deltaXGlobal = 0.0;
    double deltaYGlobal = 0.0;

    //The global position of the robot on the field
    double xPosGlobal = xStartPos; //Initializing global X position
    double yPosGlobal = yStartPos; //Initializing global Y position

    // ------ Extra Functions ------ //

    /* Moved to MathClass for better object oreintation

    //Formula for radians to degrees is radian * 180/π 
    double radToDeg(double rad){
        return (rad) * (180/M_PI);
    }
    //Formula for degrees to radians is degree * π/180
    double degToRad(double deg){
        return (deg) * (M_PI/180);
    }

    double clamp(double n, double lower, double upper) {
     return std::max(lower, std::min(n, upper));
    }*/

    /* || ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~ Odometry Task ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~ || */

    int odomTask(){
        
        pros::lcd::set_text(1, "Odom Task Started");

        //We want to recieve values in degrees so we set our motors
        
        LTrack.reset();
	    RTrack.reset();
	    STrack.reset();

        xPosGlobal = 0;
        yPosGlobal = 0;

        //This is an inifite loop so that our odom will not skip and it will last the duration of the thread.

        while (true) {
            //Set the tracking wheel variable to the encoder position each loop
            leftTrackPos = LTrack.get_value(); 
            rightTrackPos = RTrack.get_value(); 
            strafeTrackPos = STrack.get_value();

            //The distance traveled by each wheel per loop. Refer to "Extra functions" for math.
            deltaDistL = (MathClass::toRadians(leftTrackPos - prevLPos)) * trackingWheelRad; //Distance traveled by left tracking wheel. Radians spun * the radius.
            deltaDistR = (MathClass::toRadians(rightTrackPos - prevRPos)) * trackingWheelRad; //Distance traveled by right tracking wheel. Radians spun * the radius.
            deltaDistS = (MathClass::toRadians(strafeTrackPos - prevSPos)) * trackingWheelRad; //Distance traveled by strafe tracking wheel. Radians spun * the radius.
            
            //Set previous values for the next iteration
            prevLPos = leftTrackPos;
            prevRPos = rightTrackPos;
            prevSPos = strafeTrackPos;

            //We add the change in distance for this iteration to the total (+= instead of = to *add* to the total)
            totalDeltaDistL += deltaDistL; //Adding our change in distance to the total left tracking distance
            totalDeltaDistR += deltaDistR; //Adding our change in distance to the total left tracking distance

            //Here we update the current oreintation or angle of the robot. Personal note below.
            /*
                To calculate this value we can use either a gyro or the tracking wheels
                I plan to add a feature that will filter the data to avoid any errors during the match.
                This feature will watch for outliers in the data and switch angle measuring mediums based
                on large skips in the dataset over a buffered period of time.

            */
           //This takes our start position and finds our absolute position using the total change in distance of each side divided by the wheel radius. 
           //Arc length formula is Length = radius * theta. So to find theta we can use Length/radius = theta. 
           //We are finding the arc of the tracking center. Furthest dist - nearest dist = center dist
           currentAbsoluteOrientation = angleStartPos - ((totalDeltaDistL - totalDeltaDistR) / (leftTrackingRad + rightTrackingRad)); 

           //We update the change in theta or angle of the robot
           deltaTheta = currentAbsoluteOrientation - prevOreintation;

           //Next we update the previous angle variable for the next loop;
           prevOreintation = currentAbsoluteOrientation;

           // -~-~-~- Logic -~-~-~- //

           //If our change in angle is 0 then our heading remains the same
           if(deltaTheta == 0){
                
                //If our angle is the same or 0 then we need to calculate our local offset
                deltaLocalX = deltaDistS; //Setting the change in our X postion will be the change in distance of our strafing wheel
               
                /*If our angle is the same as the start angle then we our change in Y coordinate  
                will be the same as the change in distance of our L or R tracking wheel */
                deltaLocalY = deltaDistR; //The change in our Y position to the change in distance traveled
           }
           
            //Otherwise if our angle has changed then calculate the new position with angle factored in
            else {
                //Calculating our robots change in position (with angle)

               /*
                    Looking out from a vertex with angle θ, sin(θ) is the ratio of the opposite side to the hypotenuse.

                       /|
                      / |
                     /  | 	θ is the angle we calculate with sin using opposite over hypotenuse 
                    /   |   (sohcahtoa) S = o/h
                   	θ___|

               */
                
                //Take sin(average of change in angle) * ((change in strafed distance) + wheel radius)
                deltaLocalX = 2 * sin(deltaTheta / 2) * ((deltaDistS / deltaTheta) + strafeTrackingRad); 

                //Take sin(average of change in angle) * ((change in driven distance) - wheel radius)
                deltaLocalY = 2 * sin(deltaTheta / 2) * ((deltaDistR / deltaTheta) - rightTrackingRad);
            }

            //Updating the average angle of the chassis during arc. Current angle - average change in angle;
            averageOreintationDuringArc = currentAbsoluteOrientation - (deltaTheta / 2);

            deltaXGlobal = (deltaLocalY * cos(averageOreintationDuringArc)) - (deltaLocalX * sin(averageOreintationDuringArc));
            deltaYGlobal = (deltaLocalY * sin(averageOreintationDuringArc)) + (deltaLocalX * cos(averageOreintationDuringArc));

            //In the real world there are only 0 to 360 degrees which we can face. So we must filter out negative values and values > 360.
            //We can do this by wraping which is adding or subtracting 180 degrees or 2π on the unit circle until we reach a valid angle
            
            //If our angle is greater than or equal to 180 degrees then subtract 180
            while(currentAbsoluteOrientation >= 2 * M_PI) {
                
                currentAbsoluteOrientation -= 2 * M_PI; //2 * π = 180 deg
             }
            
            //If our angle is less than 0 degrees then add 180
            while(currentAbsoluteOrientation < 0) {
                
                currentAbsoluteOrientation += 2 * M_PI; //2 * π = 180 deg
             }

            //Finally we update our global positions by the change in position during this iteration
               xPosGlobal += deltaXGlobal;
               yPosGlobal += deltaYGlobal;

            //FOR TESTING 
                //pros::lcd::set_text(2, "Left Tracking Wheel: " + std::to_string(LTrack.get_value()));
                //pros::lcd::set_text(3, "Right Tracking Wheel: " + std::to_string(RTrack.get_value()));
                //pros::lcd::set_text(4, "Strafe Tracking Wheel: " + std::to_string(STrack.get_value()));
                pros::lcd::set_text(5, "Global X coordiante: " + std::to_string(xPosGlobal));
                pros::lcd::set_text(6, "Global Y coordiante: " + std::to_string(yPosGlobal));
                pros::lcd::set_text(7, "Current Angle: " + std::to_string(MathClass::toDegrees(currentAbsoluteOrientation)) + " degrees");

            //We set a delay to the loop to avoid consuming an inordinate ammount of resources
            pros::Task::delay(10); //10 milisecond delay for this thread

        }
    return 1; //end of task.
    }
};
