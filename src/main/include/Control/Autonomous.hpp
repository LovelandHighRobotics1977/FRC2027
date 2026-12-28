#ifndef _COMMANDS_AUTONOMOUS_H
#define _COMMANDS_AUTONOMOUS_H

#include "headers/Headers.hpp"

#include "subsystems/Drivetrain/DriveSubsystem.hpp"

#include "subsystems/Drivetrain/Commands.hpp"

#include "subsystems/Mechanism/MechFunctions.hpp"


/*
Run : Shoot once and skedaddle ( In center : goes under the stage )
Basic : Shoot once, pickup and shoot, and skedaddle ( ONLY WORKS ON CENTER )
Advanced : Score as much as possible while still exiting ( ONLY WORKS ON CENTER ) ( UNRELIABLE )
Delay : Shoot, Wait 3 seconds, Do most advanced auto
Maximum : Score as much as possible ( CANNOT EXIT ) ( ONLY WORKS ON CENTER )
*/
namespace AutoInfo{
    //position, target, and color are manually set
    //use enum to set the different potential values aside from color, which will be input with an override
    static int positionSet;
    static int targetSetR;
    static int targetSetB;
    //static std::optional<frc::DriverStation::Alliance> colorSet;
    
}
//Add either a namespace or class for below
class Autonomous{
   // void setAutoRoutineValues(int position, int targetR, int targetB, std::optional<frc::DriverStation::Alliance> color);
public:
    frc2::CommandPtr newAuto();
    Autonomous(DriveSubsystem *drive, MechFunctions *mechFunctions);
private:
    DriveSubsystem* m_drive;
    MechFunctions* m_mechFunctions;
    double locations[4][3][3]={{{4.5,7.59,-90},{5.64,7.59,180},{3.3,4.03,180}},//blue left
    {{4.5,.46,90},{5.64,.46,-180},{3.3,4.03,180}},//blue right
    {{11.94,7.59,-90},{10.8, 7.59, 0},{}},//red right
    {{},{},{}}//red left
    };
    double velocities[4][5][3]={{{2,0,0},{0,-3,0}/*1.5*/,{-.44,0,-120}/*1.5s*/,{}},
    {{3,0,0}},
    {{-3,0,0}},
    {{-3,0,0}}
    };
    int outerindex=0;

};

#endif  // _COMMANDS_AUTONOMOUS_H