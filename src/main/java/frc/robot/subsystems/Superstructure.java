package frc.robot.subsystems;
//import static frc.robot.Constants.kRumbleIntensity;
//import static frc.robot.Constants.kRumbleTimeoutSecs;
//import static frc.robot.Constants.RobotK.*;

//import java.util.Optional;
//import java.util.function.DoubleConsumer;

//import com.ctre.phoenix6.Utils;

//import edu.wpi.first.wpilibj.event.EventLoop;
//import edu.wpi.first.wpilibj2.command.Command;
//import edu.wpi.first.wpilibj2.command.Commands;
//import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
//import edu.wpi.first.wpilibj2.command.button.Trigger;
//import static frc.robot.subsystems.Elevator.EleHeight.*;

//import frc.robot.Robot;
//import frc.robot.subsystems.Elevator.AlgaeHeight;
//import frc.robot.subsystems.Elevator.EleHeight;
//import frc.robot.vision.Vision;
//import frc.util.WaltLogger;
//import frc.util.WaltLogger.BooleanLogger;
//import frc.util.WaltLogger.DoubleLogger;
//import frc.util.WaltLogger.IntLogger;
//import frc.util.WaltLogger.StringLogger;

import static frc.robot.Constants.kRumbleIntensity;
import static frc.robot.Constants.kRumbleTimeoutSecs;
import static frc.robot.Constants.RobotK.*;

import java.util.Optional;
import java.util.function.DoubleConsumer;

import com.ctre.phoenix6.Utils;

import edu.wpi.first.wpilibj.event.EventLoop;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import static frc.robot.subsystems.Elevator.EleHeight.*;

import frc.robot.Robot;
import frc.robot.subsystems.Elevator.AlgaeHeight;
import frc.robot.subsystems.Elevator.EleHeight;
import frc.robot.vision.Vision;
import frc.util.WaltLogger;
import frc.util.WaltLogger.BooleanLogger;
import frc.util.WaltLogger.DoubleLogger;
import frc.util.WaltLogger.IntLogger;
import frc.util.WaltLogger.StringLogger;

public class Superstructure {
    private final Coral m_coral;// instance of Coral class to control the coral intake and scoring
    private final Finger m_finger;// instance of Finger class to control the finger that holds the coral
    private final Elevator m_ele;// instance of Elevator class to control the elevator that moves the coral to different heights
    private final Optional<Vision> m_cam1;// instance of Vision class to control the camera that takes snapshots of the coral

    public final EventLoop stateEventLoop = new EventLoop();
    private State m_state = State.IDLE; // current state of the superstructure that means it is on but does nothing

    private final Trigger trg_isSimulation = new Trigger(Robot::isSimulation); //check to see if robot in in simulator

    /* requests */
    /* reqs: auton */
    private boolean m_autonEleToHPReq = false; // check to see if auton requested to move elevator to HP
    private boolean m_autonEleToL1Req = false; // check to see if auton requested to move elevator to L1
    private boolean m_autonEleToL2Req = false; // check to see if auton requested to move elevator to L2
    private boolean m_autonEleToL3Req = false; // check to see if auton requested to move elevator to L3
    private boolean m_autonEleToL4Req = false; // check to see if auton requested to move elevator to L4
    private boolean m_autonScoreReq = false; // check to see if auton requested to score

    private boolean m_simIntook = false; // check to see if simulation requested to intook  //
    private boolean m_simScored = false; // check to see if simulation requested to scored  // 

    /* state transitions */
    /* autoTrgs */
    private final Trigger trg_autonEleToHPReq = new Trigger(() -> m_autonEleToHPReq); // check to see if auton requested to move elevator to HP
    private final Trigger trg_autonL1Req = new Trigger(() -> m_autonEleToL1Req); // check to see if auton requested to move elevator to L1
    private final Trigger trg_autonL2Req = new Trigger(() -> m_autonEleToL2Req); // check to see if auton requested to move elevator to L2
    private final Trigger trg_autonL3Req = new Trigger(() -> m_autonEleToL3Req); // check to see if auton requested to move elevator to L3
    private final Trigger trg_autonL4Req = new Trigger(() -> m_autonEleToL4Req); // check to see if auton requested to move elevator to L4
    private final Trigger trg_autonScoreReq = new Trigger(() -> m_autonScoreReq); // check to see if auton requested to score
    /* teleopTrgs */
    private final Trigger trg_teleopEleToHPReq; // check to see if teleop requested to move elevator to HP
    private final Trigger trg_teleopL1Req; // check to see if teleop requested to move elevator to L1
    private final Trigger trg_teleopL2Req; // check to see if teleop requested to move elevator to L2
    private final Trigger trg_teleopL3Req; // check to see if teleop requested to move elevator to L3
    private final Trigger trg_teleopL4Req; // check to see if teleop requested to move elevator to L4
    private final Trigger trg_teleopScoreReq; // check to see if teleop requested to score
    private final Trigger trg_algaeRemovalL2Req; // ch  eck to see if teleop requested to remove algae at L2
    private final Trigger trg_algaeRemovalL3Req; // check to see if teleop requested to remove algae at L3

    /* teleopTrgs: overrides */
    private final Trigger trg_inOverride; // check to see if teleop requested to override the state machine
    /* sim transitions */
    private final Trigger simTransTrg_intook = new Trigger(() -> m_simIntook); // check to see if simulation requested to intook
    private final Trigger simTransTrg_scored = new Trigger(() -> m_simScored); // check to see if simulation requested to scored
    /* Frsies Transition Trigs */
   private final Trigger transTrg_eleNearSetpt; // used for any ele mvmt state
    private final Trigger transTrg_topSensor; // check to see if top sensor is triggered used to move to INTOOK state
    private final Trigger transTrg_botSensor; // check to see if bottom sensor is triggered used to move to INTOOK state

    /* states */
    public final Trigger stateTrg_idle = new Trigger(stateEventLoop, () -> m_state == State.IDLE); // check to see if superstructure is in idle state
    public final Trigger stateTrg_eleToHP = new Trigger(stateEventLoop, () -> m_state == State.ELE_TO_HP); // check to see if superstructure is in ele to HP state
    public final Trigger stateTrg_intaking = new Trigger(stateEventLoop, () -> m_state == State.INTAKING); // check to see if superstructure is in intaking state
    public final Trigger stateTrg_slowIntake = new Trigger(stateEventLoop, () -> m_state == State.SLOW_INTAKE); // check to see if superstructure is in slow intake state
    public final Trigger stateTrg_intook = new Trigger(stateEventLoop, () -> m_state == State.INTOOK); // check to see if superstructure is in intook state
    public final Trigger stateTrg_eleToL1 = new Trigger(stateEventLoop, () -> m_state == State.ELE_TO_L1); // check to see if superstructure is in ele to L1 state
    public final Trigger stateTrg_eleToL2 = new Trigger(stateEventLoop, () -> m_state == State.ELE_TO_L2); // check to see if superstructure is in ele to L2 state
    public final Trigger stateTrg_eleToL3 = new Trigger(stateEventLoop, () -> m_state == State.ELE_TO_L3); // check to see if superstructure is in ele to L3 state
    public final Trigger stateTrg_eleToL4 = new Trigger(stateEventLoop, () -> m_state == State.ELE_TO_L4); // check to see if superstructure is in ele to L4 state
    public final Trigger stateTrg_scoreReady = new Trigger(stateEventLoop, () -> m_state == State.SCORE_READY); // check to see if superstructure is in score ready state
    public final Trigger stateTrg_scoring = new Trigger(stateEventLoop, () -> m_state == State.SCORING); // check to see if superstructure is in scoring state
    public final Trigger stateTrg_scored = new Trigger(stateEventLoop, () -> m_state == State.SCORED); // check to see if superstructure is in scored state

    public final Trigger stateTrg_algaeRemovalL2 = new Trigger(stateEventLoop, () -> m_state == State.ALGAE_FINGER_L2); // check to see if superstructure is in algae removal L2 state
    public final Trigger stateTrg_algaeRemovalL3 = new Trigger(stateEventLoop, () -> m_state == State.ALGAE_FINGER_L3); // check to see if superstructure is in algae removal L3 state

    public final Trigger stateTrg_eleToClimb = new Trigger(stateEventLoop, () -> m_state == State.ELE_TO_CLIMB); // check to see if superstructure is in ele to climb state
    public final Trigger stateTrg_climbReady = new Trigger(stateEventLoop, () -> m_state == State.CLIMB_READY); // check to see if superstructure is in climb ready state
    public final Trigger stateTrg_climbing = new Trigger(stateEventLoop, () -> m_state == State.CLIMBING); // check to see if superstructure is in climbing state
    public final Trigger stateTrg_climbed = new Trigger(stateEventLoop, () -> m_state == State.CLIMBED); // check to see if superstructure is in climbed state

    /* sm odds & ends */
    private final DoubleConsumer m_driverRumbler; // never used so why it here?
    private final Trigger trg_hasCoral; // check to see if superstructure has coral in it

    /* loggin' */
    private DoubleLogger log_stateIdx = WaltLogger.logDouble(kLogTab, "state idx"); // loggers for state Idx
    private StringLogger log_stateName = WaltLogger.logString(kLogTab, "state name"); // loggers for state name
    
    /* logs: state trans */
    private BooleanLogger log_autonToHPReq = WaltLogger.logBoolean(kLogTab, "AUTON to HP req"); // loggers for auton to HP request
    private BooleanLogger log_autonScoreReq = WaltLogger.logBoolean(kLogTab, "AUTON score req"); // loggers for auton score request

    private BooleanLogger log_teleopToHPReq = WaltLogger.logBoolean(kLogTab, "TELEOP to HP req"); // loggers for teleop to HP request
    private BooleanLogger log_teleopScoreReq = WaltLogger.logBoolean(kLogTab, "TELEOP score req"); // loggers for teleop score request
   
    private BooleanLogger log_eleAtSetpt = WaltLogger.logBoolean(kLogTab, "ele at setpoint"); // loggers for ele at setpoint
    private BooleanLogger log_topSensor = WaltLogger.logBoolean(kLogTab, "top beam break"); // loggers for top beam break
    private BooleanLogger log_botSensor = WaltLogger.logBoolean(kLogTab, "bot beam break"); // loggers for bot beam break
    private BooleanLogger log_eleToL1Req = WaltLogger.logBoolean(kLogTab, "ele to lvl 1 req"); // loggers for ele to lvl 1 req
    private BooleanLogger log_eleToL2Req = WaltLogger.logBoolean(kLogTab, "ele to lvl 2 req"); // loggers for ele to lvl 2 req
    private BooleanLogger log_eleToL3Req = WaltLogger.logBoolean(kLogTab, "ele to lvl 3 req"); // loggers for ele to lvl 3 req
    private BooleanLogger log_eleToL4Req = WaltLogger.logBoolean(kLogTab, "ele to lvl 4 req"); // loggers for ele to lvl 4 req
    private BooleanLogger log_algaeRemovalButton = WaltLogger.logBoolean(kLogTab, "algae removal button"); // loggers for algae removal button
    private BooleanLogger log_scoringReq = WaltLogger.logBoolean(kLogTab, "score req"); // loggers for score request

    private BooleanLogger log_hasCoral = WaltLogger.logBoolean(kLogTab, "has coral"); // loggers for has coral
    /* sim stuff */
    private BooleanLogger log_simIntook = WaltLogger.logBoolean(kLogTab, "SIM intook"); // loggers for sim intook
    private BooleanLogger log_simScored = WaltLogger.logBoolean(kLogTab, "SIM scored"); // loggers for sim scored

    /* logs: pieces */
    private IntLogger log_coralScored = WaltLogger.logInt(kLogTab, "coral scored"); // loggers for coral scored
    private int coralScored = 0; //sets coralScored to 0 at start of match

    public Superstructure( // constructor for superstructure
        Coral coral,
        Finger finger,
        Elevator ele,
        Optional<Vision> cam1,
        Trigger eleToHPReq,
        Trigger L1Req,
        Trigger L2Req,
        Trigger L3Req,
        Trigger L4Req,
        Trigger scoreReq,
        Trigger algaeRemovalL2Req,
        Trigger algaeRemovalL3Req,
        Trigger inOverride,
        Trigger simTopBeamBreak,
        Trigger simBotBeamBreak,
        DoubleConsumer driverRumbler
    ) {
        m_coral = coral;
        m_finger = finger;
        m_ele = ele;
        m_cam1 = cam1;
        
        /* state change trigs */
        transTrg_eleNearSetpt = new Trigger(() -> m_ele.nearSetpoint());
        if (!Robot.isSimulation()) {  // if not in simulation sets the top and bottom sensor triggers to the actual beam break sensors, otherwise sets them to the simulation triggers
            transTrg_topSensor = m_coral.trg_topBeamBreak;
            transTrg_botSensor = m_coral.trg_botBeamBreak;
        } else { // if in simulation sets the top and bottom sensor triggers to the simulation triggers
            transTrg_topSensor = simTopBeamBreak;
            transTrg_botSensor = simBotBeamBreak;
        }

        /* teleop trigs */
        trg_teleopEleToHPReq = eleToHPReq; // sets variables to the triggers passed in from the constructor
        trg_teleopL1Req = L1Req; // sets variables to the triggers passed in from the constructor
        trg_teleopL2Req = L2Req; // sets variables to the triggers passed in from the constructor
        trg_teleopL3Req = L3Req; // sets variables to the triggers passed in from the constructor
        trg_teleopL4Req = L4Req; // sets variables to the triggers passed in from the constructor
        trg_teleopScoreReq = scoreReq; // sets variables to the triggers passed in from the constructor
        trg_algaeRemovalL2Req = algaeRemovalL2Req; // sets variables to the triggers passed in from the constructor
        trg_algaeRemovalL3Req = algaeRemovalL3Req; // sets variables to the triggers passed in from the constructor
        /* overrides */
        trg_hasCoral = transTrg_botSensor.or(transTrg_topSensor); // sets variable to eather transTrg_botSensor or transTrg_topSensor, if either is true then trg_hasCoral is true
        trg_inOverride = inOverride; // sets variable to the trigger passed in from the constructor

        /* binded things */
        m_driverRumbler = driverRumbler; // useless

        configureStateTransitions(); // runs the configureStateTransitions method
        configureSimTransitions(); // runs the configureSimTransitions method
        configureStateActions(); // runs the configureStateActions method
    }

    private Command takeCam1Snapshots() { // does what it says it does, takes snapshots from cam1 if it is present
        return Commands.runOnce(() -> {
            if (m_cam1.isPresent()) {
                m_cam1.get().takeBothSnapshots();
            }
        });
    }
    
    private void configureStateTransitions() {
        (stateTrg_idle.and(trg_teleopEleToHPReq).and(trg_inOverride.negate()).and(RobotModeTriggers.teleop())) // if in idle state and teleop requested to move elevator to HP and not in override and in teleop mode, then change state to ELE_TO_HP
            .onTrue(changeStateCmd(State.ELE_TO_HP));
        (stateTrg_eleToHP.debounce(0.04).and(trg_inOverride.negate()).and(transTrg_eleNearSetpt)) // if in ELE_TO_HP state and not in override and elevator is near setpoint, then change state to INTAKING
            .onTrue(changeStateCmd(State.INTAKING));
        (stateTrg_intaking.and(trg_inOverride.negate()).and(transTrg_topSensor)) // if in intaking and not in overide and top sensor is triggured then change state to slow intaking
            .onTrue(changeStateCmd(State.SLOW_INTAKE));
        (stateTrg_intaking.and(trg_inOverride.negate()).and(transTrg_botSensor))// if in intaking and not in overide and top sensor is triggured then change state to intook
            .onTrue(changeStateCmd(State.INTOOK));
        (stateTrg_slowIntake.and(trg_inOverride.negate()).and(transTrg_botSensor))// if in slow intaking and not in overide and bottom sensor is triggured the in change state to intook
            .onTrue(changeStateCmd(State.INTOOK));
        (trg_hasCoral.and(trg_inOverride.negate()).and(trg_teleopL1Req).and(RobotModeTriggers.teleop()))// if in has coral and not in overide and L1 request and in teleop then change state to ELE_To_L1
            .onTrue(changeStateCmd(State.ELE_TO_L1));
        ((trg_hasCoral).and(trg_inOverride.negate()).and(trg_teleopL2Req).and(RobotModeTriggers.teleop()))// if in has coral and not in overide and L2 request and in teleop then change state to ELE_To_L2
            .onTrue(changeStateCmd(State.ELE_TO_L2));
        ((trg_hasCoral).and(trg_inOverride.negate()).and(trg_teleopL3Req).and(RobotModeTriggers.teleop()))// if in has coral and not in overide and L3 request and in teleop then change state to ELE_To_L3
            .onTrue(changeStateCmd(State.ELE_TO_L3));
        (trg_hasCoral.and(trg_inOverride.negate()).and(trg_teleopL4Req).and(RobotModeTriggers.teleop()))// if in has coral and not in overide and L4 request and in teleop then change state to ELE_To_L4
            .onTrue(changeStateCmd(State.ELE_TO_L4));
        /* TODO: make debouncer time faster */
        (stateTrg_eleToL1.and(trg_inOverride.negate()).debounce(0.5).and(transTrg_eleNearSetpt))// if in state eleToL1 and not in overide and elevator is near setpoint then change state to SCORE_READY    add debounce
            .onTrue(changeStateCmd(State.SCORE_READY)); 
        (stateTrg_eleToL2.and(trg_inOverride.negate()).debounce(0.5).and(transTrg_eleNearSetpt))// if in state eleToL2 and not in overide and elevator is near setpoint then change state to SCORE_READY    add debounce
            .onTrue(changeStateCmd(State.SCORE_READY)); 
        (stateTrg_eleToL3.and(trg_inOverride.negate()).debounce(0.5).and(transTrg_eleNearSetpt))// if in state eleToL3 and not in overide and elevator is near setpoint then change state to SCORE_READY    add debounce
            .onTrue(changeStateCmd(State.SCORE_READY)); 
        (stateTrg_eleToL4.and(trg_inOverride.negate()).debounce(0.5).and(transTrg_eleNearSetpt))// if in state eleToL4 and not in overide and elevator is near setpoint then change state to SCORE_READY    add debounce
            .onTrue(changeStateCmd(State.SCORE_READY)); 
        (stateTrg_scoreReady.and(trg_inOverride.negate()).and(trg_teleopScoreReq).and(RobotModeTriggers.teleop())) // if in state scoreReady and not in overide and score request and in teleop then change state to SCORING
            .onTrue(changeStateCmd(State.SCORING));
        (stateTrg_scoring.and(trg_inOverride.negate()).and(transTrg_botSensor.negate())) // if in state scoring and not in overide and bot sensor is not triggered then change state to SCORED
            .onTrue(changeStateCmd(State.SCORED));
        (stateTrg_scored.and(trg_inOverride.negate()).debounce(0.2)) // if in state scored and not in overide and debounce time has passed then change state to ELE_TO_HP   add debounce
            .onTrue(changeStateCmd(State.ELE_TO_HP));
        
        (trg_hasCoral.negate().and(trg_algaeRemovalL2Req)).and(RobotModeTriggers.teleop())// if not in has coral and algae removal L2 request and in teleop then change state to ALGAE_FINGER_L2
            .onTrue(changeStateCmd(State.ALGAE_FINGER_L2));
        (trg_hasCoral.negate().and(trg_algaeRemovalL3Req)).and(RobotModeTriggers.teleop())// if not in has coral and algae removal L3 request and in teleop then change state to ALGAE_FINGER_L3
            .onTrue(changeStateCmd(State.ALGAE_FINGER_L3));
        (stateTrg_algaeRemovalL2.and(trg_algaeRemovalL2Req.negate()).and(RobotModeTriggers.teleop()))// if in state ALGAE_FINGER_L2 and algae removal L2 request is not active and in teleop then change state to ELE_TO_HP
            .onTrue(changeStateCmd(State.ELE_TO_HP));
        (stateTrg_algaeRemovalL3.and(trg_algaeRemovalL3Req.negate()).and(RobotModeTriggers.teleop()))// if in state ALGAE_FINGER_L3 and algae removal L3 request is not active and in teleop then change state to ELE_TO_HP
            .onTrue(changeStateCmd(State.ELE_TO_HP));

        (stateTrg_idle.and(trg_autonEleToHPReq).and(RobotModeTriggers.autonomous()))// if in state idle and auton requested to move elevator to HP and in autonomous then change state to ELE_TO_HP
            .onTrue(changeStateCmd(State.ELE_TO_HP));
        (trg_hasCoral.and(trg_autonL1Req).and(RobotModeTriggers.autonomous()))// if in has coral and auton requested to move elevator to L1 and in autonomous then change state to ELE_TO_L1
            .onTrue(changeStateCmd(State.ELE_TO_L1));
        (trg_hasCoral.and(trg_autonL2Req).and(RobotModeTriggers.autonomous()))// if in has coral and auton requested to move elevator to L2 and in autonomous then change state to ELE_TO_L2
            .onTrue(changeStateCmd(State.ELE_TO_L2));
        (trg_hasCoral.and(trg_autonL3Req).and(RobotModeTriggers.autonomous()))// if in has coral and auton requested to move elevator to L3 and in autonomous then change state to ELE_TO_L3
            .onTrue(changeStateCmd(State.ELE_TO_L3));
        (trg_hasCoral.and(trg_autonL4Req).and(RobotModeTriggers.autonomous()))// if in has coral and auton requested to move elevator to L4 and in autonomous then change state to ELE_TO_L4
            .onTrue(changeStateCmd(State.ELE_TO_L4));
        (stateTrg_scoreReady.and(trg_autonScoreReq).and(RobotModeTriggers.autonomous())) // if in state scoreReady and auton requested to score and in autonomous then change state to SCORING
            .onTrue(changeStateCmd(State.SCORING));
    }

    // cuz i dont have a joystick myself and ill usually use sim at home, im going to automate everything
    // stuff will prolly get added as i need them
    private void configureSimTransitions() { // name for meathoid configureSimTransitions
        // (stateTrg_idle.and(() -> Utils.isSimulation()).and(RobotModeTriggers.teleop())).debounce(1) 
        //     .onTrue(
        //         Commands.runOnce(() -> m_eleToHPStateTransReq = true)
        //     );
        (stateTrg_intaking.and(() -> Utils.isSimulation()).and(RobotModeTriggers.teleop())).debounce(0.5) // if in state intaking and in simulation and in teleop then change state to intook   add debounce
            .onTrue(simIntook());
        // (stateTrg_intook.and(() -> Utils.isSimulation())).debounce(1)
        //     .onTrue(
        //         Commands.sequence(
        //             Commands.runOnce(() -> m_eleToL4Req = true)
        //         )
        //     );
        (stateTrg_scoreReady.and(() -> Utils.isSimulation()).and(RobotModeTriggers.teleop())).debounce(0.5)// if in state scoreReady and in simulation and in teleop then change state to scoring   add debounce
            .onTrue(simScored());
        // (stateTrg_scoring.and(() -> Utils.isSimulation()).and(RobotModeTriggers.teleop())).debounce(0.5)
        //     .onTrue(simScored());

        simTransTrg_intook // if trigger in state intook and in simulation and in teleop then change state to intook and change m_simInTook to false   add debounce
            .onTrue(
                Commands.sequence(
                    changeStateCmd(State.INTOOK),
                    Commands.runOnce(() -> m_simIntook = false)
                )
            );

        simTransTrg_scored// if trigger in state scored and in simulation then change state to scoring and change m_simScored to false   add debounce
            .onTrue(
                Commands.sequence(
                    changeStateCmd(State.SCORING),
                    Commands.waitSeconds(.5),
                    changeStateCmd(State.SCORED),
                    Commands.runOnce(() -> m_simScored = false)
                ));
    }

    private void configureStateActions() {// name for meathoid configureStateActions
        stateTrg_idle // if in state idle then reset everything
            .onTrue(resetEverything());

        stateTrg_eleToHP// if trigger in state eleToHP then move HieghtCoral elevator to HP and change m_autonEleToHPReq to false
            .onTrue(
                Commands.parallel(
                    m_ele.toHeightCoral(() -> HP),
                    Commands.runOnce(() -> m_autonEleToHPReq = false)
                )
            );

        stateTrg_intaking// if trigger in state intaking then run fast intake and wait until top beam break is triggered and print "RUMBLE coming to a controller near you soon..."
            .onTrue(
                Commands.sequence(
                    m_coral.fastIntake(),
                    Commands.waitUntil(m_coral.trg_topBeamBreak),
                    Commands.print("RUMBLE coming to a controller near you soon...")
                    // driverRumble(kRumbleIntensity, kRumbleTimeoutSecs)
                )
            );

        stateTrg_slowIntake// if trigger in state slowIntake then run slow intake and wait until bottom beam break is triggered and cam 1 takes snapshots
            .onTrue(
                Commands.sequence(
                    Commands.deadline(Commands.waitUntil(m_coral.trg_botBeamBreak),
                        Commands.repeatingSequence(
                            m_coral.slowIntake(),
                            Commands.waitSeconds(1),
                            m_coral.slowIntakeReversal(),
                            Commands.waitSeconds(0.05)
                        )
                    )
                ).alongWith(takeCam1Snapshots())
            );
        
        stateTrg_intook// if trigger in state intook then stop intake and print "in intook the state"
            .onTrue(m_coral.stopCoralMotorCmd().alongWith(Commands.print("in intook the state")));
        
        stateTrg_eleToL1
            .onTrue(
                Commands.parallel(
                    m_ele.toHeightCoral(() -> L1),
                    Commands.runOnce(() -> m_autonEleToL1Req = false)
                )
            );

        stateTrg_eleToL2// if trigger in state eleToL2 then move elevator to HieghtCoral to L2 and change m_autonEleToL2Req to false
            .onTrue(
                Commands.parallel(
                    m_ele.toHeightCoral(() -> L2), 
                    Commands.runOnce(() -> m_autonEleToL2Req = false)
                )
            );

        stateTrg_eleToL3// if trigger in state eleToL3 then move elevator to HieghtCoral to L3 and change m_autonEleToL3Req to false
            .onTrue(
                Commands.parallel(
                    m_ele.toHeightCoral(() -> L3),
                    Commands.runOnce(() -> m_autonEleToL3Req = false)
                )
            );

        stateTrg_eleToL4// if trigger in state eleToL4 then move elevator to HieghtCoral to L4 and change m_autonEleToL4Req to false
            .onTrue(
                Commands.parallel(
                    m_ele.toHeightCoral(() -> L4),
                    Commands.runOnce(() -> m_autonEleToL4Req = false)
                )
            );

        stateTrg_scoreReady// if trigger in state scoreReady then print "in score ready the state" and take cam 1 snapshots
            .onTrue(
                Commands.print("RUMBLE coming to a controller near you soon...").alongWith(takeCam1Snapshots())
                // driverRumble(kRumbleIntensity, kRumbleTimeoutSecs)
            );

        stateTrg_scoring// if trigger in state scoring then score coral, wait until bottom beam break is not triggered, stop intake and print "in scoring the state" and take cam 1 snapshots
            .onTrue(
                Commands.sequence(
                    m_coral.score(),
                    Commands.waitUntil(m_coral.trg_botBeamBreak.negate()),
                    m_coral.stopCoralMotorCmd(),
                    Commands.print("in scoring the state")
                ).alongWith(takeCam1Snapshots())
            );

        // CURRENTLY UNUSED
        // stateTrg_scored
        //     .onTrue(
        //         Commands.sequence(
        //             Commands.waitSeconds(0.2),
        //             Commands.print("RUMBLE coming to a controller near you soon...")
        //         )
        //         // driverRumble(kRumbleIntensity, kRumbleTimeoutSecs)
        //     );

        stateTrg_algaeRemovalL2// if trigger in state algaeRemovalL2 then move elevator to HieghtAlgae to L2 and run algae removal
            .onTrue(
                Commands.parallel(
                    m_ele.toHeightAlgae(() -> AlgaeHeight.L2),
                    algaeRemoval()
                )
            );

        stateTrg_algaeRemovalL3// if trigger in state algaeRemovalL3 then move elevator to HieghtAlgae to L3 and run algae removal
            .onTrue(
                Commands.parallel(
                    m_ele.toHeightAlgae(() -> AlgaeHeight.L3),
                    algaeRemoval()
                )
            );

        // stateTrg_eleToClimb
        //     .onTrue();

        // stateTrg_climbReady
        //     .onTrue(null);

        // stateTrg_climbing
        //     .onTrue(null);

        // stateTrg_climbed
        //     .onTrue(null);
    }

    /* state change methods */
    private Command changeStateCmd(State newState) {// method to change state of superstructure
        return Commands.runOnce(() -> { // run once command to change state of superstructure
            if (newState == m_state) {
                return;
            }
            System.out.println("[SUPER] Changing state from (" + m_state.name + ") to (" + newState.name + ")");// print the state change
            m_state = newState;
            log_stateIdx.accept(m_state.idx); // loggers for state Idx
            log_stateName.accept(m_state.name); // loggers for state name
            if (newState == State.SCORED) { // if new state is scored then increment coralScored and log it
                coralScored++;
                log_coralScored.accept(coralScored);
            }
        });
    }

    public Command forceIdle() { // method to force superstructure to idle state
        return (changeStateCmd(State.IDLE));
    }

    public Command forcetoHP() {// method to force superstructure to ele to HP state
        return (changeStateCmd(State.ELE_TO_HP));
    }
    public Command forceStateToIntake() { //    method to force superstructure to intaking state
        return (changeStateCmd(State.INTAKING));
    }
   public Command forceShoot() {// method to force superstructure to scoring state
        return m_coral.score();
    }
    public Command changeStateToScored() {// method to force superstructure to scored state
        return (changeStateCmd(State.SCORED));
    }
    public Command forceL1() {// method to force superstructure to ele to L1 state
        return (changeStateCmd(State.ELE_TO_L1));
    }
    public Command forceL2() {// method to force superstructure to ele to L2 state
        return (changeStateCmd(State.ELE_TO_L2));
    }
    public Command forceL3() {// method to force superstructure to ele to L3 state
        return (changeStateCmd(State.ELE_TO_L3));
    }
    public Command forceL4() {// method to force superstructure to ele to L4 state
        return (changeStateCmd(State.ELE_TO_L4));
    }

    /* methods that Actually Do Things */
    public Command resetEverything() {// method to reset everything in superstructure  // stopsCoralMotorCmd, moves elevator to home, and rumbles controller for kRumbleTimeoutSecs
        return Commands.sequence(
            m_coral.stopCoralMotorCmd(),
            Commands.print("in reset everything"),
            m_ele.toHeightCoral(() -> HOME),
            driverRumble(0, kRumbleTimeoutSecs)
        );
    }

    public Command algaeRemoval() { // method to run algae removal runs basAlgaeRemoval method
        return baseAlgaeRemoval();
    }

    public Command baseAlgaeRemoval() {// method to run algae removal, moves finger out and runs wheels for algae removal, then moves finger in and stops coral motor
        return Commands.startEnd(
            () -> {
                m_finger.fingerOut();
                m_coral.runWheelsAlgaeRemoval();
            }, () -> {
                m_finger.fingerIn();
                m_coral.stopCoralMotor();
            }
        );
    }

    public Trigger getBottomBeamBreak() { // method to get bottom beam break trigger
        return m_coral.trg_botBeamBreak;
    }

    public Trigger getTopBeamBreak() {// method to get top beam break trigger
        return m_coral.trg_topBeamBreak;
    }

    /* to be used in auton */
    public Command autonEleToHPReq() { // method to request auton to move elevator to HP
        return Commands.runOnce(() -> m_autonEleToHPReq = true);
    }

    public Command autonEleToL1Req() {// method to request auton to move elevator to L1
        return Commands.runOnce(() -> m_autonEleToL1Req = true);
    }

    public Command autonEleToL2Req() {// method to request auton to move elevator to L2
        return Commands.runOnce(() -> m_autonEleToL2Req = true);
    }

    public Command autonEleToL3Req() {// method to request auton to move elevator to L3
        return Commands.runOnce(() -> m_autonEleToL3Req = true);
    }

    public Command autonEleToL4Req() {// method to request auton to move elevator to L4
        return Commands.runOnce(() -> m_autonEleToL4Req = true);
    }

    // use this in autonfactory
    public Command autonEleToScoringPosReq(EleHeight height) { // method to request auton to move elevator to scoring position based on height parameter
        if(height == L1) {
            return autonEleToL1Req();
        } else if(height == L2) {
            return autonEleToL2Req();
        } else if(height == L3) {
            return autonEleToL3Req();
        } else if(height == L4) {
            return autonEleToL4Req();
        } else {
            return Commands.print("invalid height for auton score req. wanted " + height);
        }
    }

    public Command autonPreloadReq() { //auton preload request, changes state to INTOOK, which is the state that the robot should be in at the start of the match
        return (changeStateCmd(State.INTOOK));
    }

    public Command autonScoreReq() { // method to request auton to score, prints "score" and changes m_autonScoreReq to true
        return Commands.sequence(
            Commands.print("score"),
            Commands.runOnce(() -> m_autonScoreReq = true)
        );
    }

    /* to be used in sim */
    public Command simIntook() { // method to request sim intook
        return Commands.runOnce(() -> m_simIntook = true);
    }

    public Command simScored() { // method to request sim scored
        return Commands.runOnce(() -> m_simScored = true);
    }

    /* rumblin' */
    private Command driverRumble(double intensity, double secs) {// method to rumble controller for a certain amount of time, starts rumble at intensity and stops rumble after secs
        return Commands.startEnd(
           () -> m_driverRumbler.accept(intensity),
           () -> m_driverRumbler.accept(0)
        ).withTimeout(secs);
    }

    /* loggin' */
   public void logState() { // method to log state, logs state index and state name
        log_stateIdx.accept(m_state.idx);
        log_stateName.accept(m_state.name);
    }

    public void logRequests() {// method to log requests, logs auton to HP request, auton score request, teleop to HP request, teleop score request, ele to L1 request, ele to L2 request, ele to L3 request, ele to L4 request, and algae removal button
        log_autonToHPReq.accept(trg_autonEleToHPReq);
        log_autonScoreReq.accept(trg_autonScoreReq);

        log_teleopToHPReq.accept(trg_teleopEleToHPReq);
        log_teleopScoreReq.accept(trg_teleopScoreReq);

        log_eleToL1Req.accept(trg_teleopL1Req);
        log_eleToL2Req.accept(trg_teleopL2Req);
        log_eleToL3Req.accept(trg_teleopL3Req);
        log_eleToL4Req.accept(trg_teleopL4Req);

        log_algaeRemovalButton.accept(trg_algaeRemovalL2Req.or(trg_algaeRemovalL3Req));
    }

    public void logStateChangeReqs() {// method to log state change requests, logs ele near setpoint, top sensor, bot sensor, has coral, and scoring request
        // TODO: readd logging back in

        log_eleAtSetpt.accept(transTrg_eleNearSetpt);
        log_topSensor.accept(transTrg_topSensor);
        log_botSensor.accept(transTrg_botSensor);

        log_hasCoral.accept(trg_hasCoral);
        log_scoringReq.accept(trg_teleopScoreReq.or(trg_autonScoreReq));
    }

    public void logSimThings() { // method to log sim things, logs sim intook and sim scored
        log_simIntook.accept(m_simIntook);
        log_simScored.accept(m_simScored);
    }

    public void periodic() {// method to run periodically, polls state event loop, logs requests, logs state change requests, logs state, and if in simulation logs sim things
        stateEventLoop.poll();
        logRequests();
        logStateChangeReqs();
        logState();

        if(Robot.isSimulation()) {
            logSimThings();
        }
    }

    public enum State { // enum for superstructure states, each state has an index and a name
        IDLE(0, "idle"),// IDLE ind 0 name idle
        ELE_TO_HP(1, "ele to intake"),// ELE_TO_HP ind 1 name ele to intake
        INTAKING(2, "intaking"),// INTAKING ind 2 name intaking
        SLOW_INTAKE(3, "slow intake"),// SLOW_INTAKE ind 3 name slow intake
        INTOOK(4, "intook"),// INTOOK ind 4 name intook
        ELE_TO_L1(5.1, "ele to L1"),// ELE_TO_L1 ind 5.1 name ele to L1
        ELE_TO_L2(5.2, "ele to L2"),// ELE_TO_L2 ind 5.2 name ele to L2
        ELE_TO_L3(5.3, "ele to L3"),// ELE_TO_L3 ind 5.3 name ele to L3
        ELE_TO_L4(5.4, "ele to L4"),// ELE_TO_L4 ind 5.4 name ele to L4
        SCORE_READY(6, "score ready"),// SCORE_READY ind 6 name score ready
        SCORING(7, "scoring"),// SCORING ind 7 name scoring
        SCORED(8, "scored"),// SCORED ind 8 name scored
        
        ALGAE_FINGER_L2(9.2, "algae finger"),// ALGAE_FINGER_L2 ind 9.2 name algae finger
        ALGAE_FINGER_L3(9.3, "algae finger"),// ALGAE_FINGER_L3 ind 9.3 name algea finger

        ELE_TO_CLIMB(10, "ele to climb"),// ELE_TO_CLIMB ind 10 name ele to climb
        CLIMB_READY(11, "climb ready"),// CLIMB_READY ind 11 name climb ready
        CLIMBING(12, "climbing"),// CLIMBING ind 12 name climbing
        CLIMBED(13, "climbed");// CLIMBED ind 13 name climbed

        public final double idx; // PF double idx
        public final String name;// PF String name
  
        private State(double index, String _name) { // constructor for State intizializing inx and name
            idx = index;
            name = _name;
        }
    }
}