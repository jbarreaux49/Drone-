/*
 * DLA2 Path Planner ROS - helper_functions.h
 *
 *  Author: Jesus Pestana <pestana@icg.tugraz.at>
 *  Created on: Dec 19, 2019
 *  Modified: Jun Zhang <jun.zhang@tugraz.at> (October 2024)
 *
 */


#ifndef DLA2_PATH_PLANNER_HELPER_FUNCTIONS_H_
#define DLA2_PATH_PLANNER_HELPER_FUNCTIONS_H_

#include <memory>
#include <dynamicEDT3D/dynamicEDTOctomap.h>
#include <dla2_path_planner/distance_map.h>

#include <ompl/base/SpaceInformation.h>
#include <ompl/base/objectives/PathLengthOptimizationObjective.h>
#include <ompl/base/objectives/StateCostIntegralObjective.h>
#include <ompl/base/objectives/MaximizeMinClearanceObjective.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/base/samplers/informed/PathLengthDirectInfSampler.h>
#include <ompl/base/StateValidityChecker.h>
#include <ompl/base/MotionValidator.h>
// For ompl::msg::setLogLevel
#include "ompl/util/Console.h"

// The supported optimal planners, in alphabetical order
#include <ompl/geometric/planners/prm/PRMstar.h>
#include <ompl/geometric/planners/rrt/RRTstar.h>


// For boost program options
#include <boost/program_options.hpp>
// For string comparison (boost::iequals)
#include <boost/algorithm/string.hpp>
// For std::make_shared
#include <memory>

#include <fstream>

namespace ob = ompl::base;
namespace og = ompl::geometric;

// An enum of supported optimal planners, alphabetical order
enum optimalPlanner
{
    PLANNER_BFMTSTAR,
    PLANNER_BITSTAR,
    PLANNER_CFOREST,
    PLANNER_FMTSTAR,
    PLANNER_INF_RRTSTAR,
    PLANNER_PRMSTAR,
    PLANNER_RRTSTAR,
    PLANNER_SORRTSTAR,
};

// An enum of the supported optimization objectives, alphabetical order
enum planningObjective
{
    OBJECTIVE_PATHCLEARANCE,
    OBJECTIVE_PATHLENGTH,
    OBJECTIVE_THRESHOLDPATHLENGTH,
    OBJECTIVE_WEIGHTEDCOMBO
};

// Parse the command-line arguments
bool argParse(int argc, char** argv, double *runTimePtr, optimalPlanner *plannerPtr, planningObjective *objectivePtr, std::string *outputFilePtr);

// Simple "collision checker" (2D). For this demo, the robot's state space
// lies in [0,1]x[0,1], with a circular obstacle of radius 0.25
// centered at (0.5,0.5). Any states lying in this circular region are
// considered "in collision".
class ValidityChecker : public ob::StateValidityChecker
{
public:
    ValidityChecker(const ob::SpaceInformationPtr& si) :
        ob::StateValidityChecker(si) {}

    // Returns whether the given state's position overlaps the
    // circular obstacle
    bool isValid(const ob::State* state) const override
    {
        return this->clearance(state) > 0.0;
    }

    // Returns the distance from the given state's position to the
    // boundary of the circular obstacle.
    double clearance(const ob::State* state) const override
    {
        // We know we're working with a RealVectorStateSpace in this
        // example, so we downcast state into the specific type.
        const auto* state2D =
            state->as<ob::RealVectorStateSpace::StateType>();

        // Extract the robot's (x,y) position from its state
        double x = state2D->values[0];
        double y = state2D->values[1];

        // Distance formula between two points, offset by the circle's
        // radius
        return sqrt((x-0.5)*(x-0.5) + (y-0.5)*(y-0.5)) - 0.25;
    }
};

// Simple "collision checker" in 3D Space. For this demo, a cube obstacle of side lenth 0.5
// centered at (0.5,0.5,0.5). Any states lying in this sphere region are considered "in collision".
class ValidityChecker3D : public ob::StateValidityChecker
{
public:
    ValidityChecker3D(const ob::SpaceInformationPtr& si) :
        ob::StateValidityChecker(si) {}

    // Returns whether the given state's position overlaps the sphere obstacle
    bool isValid(const ob::State* state) const override
    {
        return this->clearance(state) > 0.0;
    }

    // Returns the distance from the given state's position to the
    // boundary of the sphere obstacle.
    double clearance(const ob::State* state) const override
    {
        // We know we're working with a RealVectorStateSpace in this
        // example, so we downcast state into the specific type.
        const auto* state3D =
            state->as<ob::RealVectorStateSpace::StateType>();

        // Extract the robot's (x,y,z) position from its state
        double x = state3D->values[0];
        double y = state3D->values[1];
        double z = state3D->values[2];

        // Distance formula between two points, offset by the cube's diagonal line
        return sqrt((x-0.5)*(x-0.5) + (y-0.5)*(y-0.5) + (z-0.5)*(z-0.5)) - sqrt(0.5);
    }
};

// ------------------------------------[STUDENT TODO]-----------------------------------------------
// add a new "collision checker" below using dynamic_edt_3d
// -------------------------------------------------------------------------------------------------
class ValidityChecker3DWDistMap : public ob::StateValidityChecker
{
private:
    std::shared_ptr<DLA2DistanceMap> p_distmap;
public:
    ValidityChecker3DWDistMap(const ob::SpaceInformationPtr& si, std::shared_ptr<DLA2DistanceMap> p_distmap_in) :
        ob::StateValidityChecker(si), p_distmap(p_distmap_in) {}
    
    bool isValid(const ob::State* state) const override
    {
        const float drone_radius = 0.0;
        return this->clearance(state) > drone_radius;
    }

    double clearance(const ob::State* state) const override
    {
        // Get the robot's position from its state
        octomap::point3d position;
        {
            const auto* state3D =
                state->as<ob::RealVectorStateSpace::StateType>();

            double x = state3D->values[0];
            double y = state3D->values[1];
            double z = state3D->values[2];

            position.x() = x;
            position.y() = y;
            position.z() = z;
        }

        const octomap::OcTree &octree = p_distmap->getOcTree();

        octomap::point3d closestObst;
        float distance;

        p_distmap->getDistanceMap().getDistanceAndClosestObstacle(position, distance, closestObst);

        return distance;
    }
};


// Our "motion validator" / "collision checker during motion" using octomap / dynamic_edt_3d
class MotionValidator3DWDistMap : public ob::MotionValidator
{
private:
    std::shared_ptr<DLA2DistanceMap> p_distmap;
public:
    MotionValidator3DWDistMap(const ob::SpaceInformationPtr &si, std::shared_ptr<DLA2DistanceMap> p_distmap_in) :
        ob::MotionValidator(si), p_distmap(p_distmap_in) {}

    /** \brief Check if the path between two states (from \e s1 to \e s2) is valid. This function assumes \e s1
         is valid.

        \note This function updates the number of valid and invalid segments. */
    bool checkMotion(const ob::State *s1, const ob::State *s2) const {

        std::pair<ob::State *, double> lastValid;
        lastValid.first = si_->allocState(); lastValid.second = 0;
        bool motion_is_valid = checkMotion( s1, s2, lastValid);
        si_->freeState(lastValid.first);

        return motion_is_valid;
    }

    /** \brief Check if the path between two states is valid. Also compute the last state that was
        valid and the time of that state. The time is used to parametrize the motion from \e s1 to \e s2, \e s1
        being at t =
        0 and \e s2 being at t = 1. This function assumes \e s1 is valid.
        \param s1 start state of the motion to be checked (assumed to be valid)
        \param s2 final state of the motion to be checked
        \param lastValid first: storage for the last valid state (may be nullptr, if the user does not care
        about the exact state); this need not be different from \e s1 or \e s2. second: the time (between 0 and
        1) of the last valid state, on the motion from \e s1 to \e s2. If the function returns false, \e
        lastValid.first must be set to a valid state, even if that implies copying \e s1 to \e lastValid.first
        (in case \e lastValid.second = 0). If the function returns true, \e lastValid.first and \e
        lastValid.second should \b not be modified.

        \note This function updates the number of valid and invalid segments. */
    bool checkMotion(const ob::State *s1, const ob::State *s2, std::pair<ob::State *, double> &lastValid) const {
        octomap::point3d origin;
        {
            // We know we're working with a RealVectorStateSpace in this
            // example, so we downcast state into the specific type.
            const auto* state3D =
                s1->as<ob::RealVectorStateSpace::StateType>();

            // Extract the robot's (x,y,z) position from its state
            double x = state3D->values[0];
            double y = state3D->values[1];
            double z = state3D->values[2];

            origin.x() = x;
            origin.y() = y;
            origin.z() = z;
        }

        octomap::point3d goal;
        {
            // We know we're working with a RealVectorStateSpace in this
            // example, so we downcast state into the specific type.
            const auto* state3D =
                s2->as<ob::RealVectorStateSpace::StateType>();

            // Extract the robot's (x,y,z) position from its state
            double x = state3D->values[0];
            double y = state3D->values[1];
            double z = state3D->values[2];

            goal.x() = x;
            goal.y() = y;
            goal.z() = z;
        }
        octomap::point3d direction;
        double maxRange;
        bool ignoreUnknownCells=true; //default: false;
        {
            direction = goal - origin;
            maxRange = direction.norm();
            direction.normalize();
        }

        const octomap::OcTree &octree = p_distmap->getOcTree();
        octomap::point3d end;
        bool occupied = octree.castRay( origin, direction, end, ignoreUnknownCells, maxRange);

        if (occupied) {
            octomap::point3d intersection;
            double delta = 0.05;
            bool success = octree.getRayIntersection( origin, direction, end, intersection, delta);

            // We know we're working with a RealVectorStateSpace in this
            // example, so we downcast state into the specific type.
            const auto* state3D =
                lastValid.first->as<ob::RealVectorStateSpace::StateType>();

            state3D->values[0] = intersection.x();
            state3D->values[1] = intersection.y();
            state3D->values[2] = intersection.z();
            lastValid.second = (intersection-origin).norm()/maxRange;
        }

        return !occupied;
    }

};

// ------------------------------------[STUDENT TODO]-----------------------------------------------
// modify this class to penalizes path changes in altitude
// -------------------------------------------------------------------------------------------------
class PathLengthOptimizationObjectiveZPenalized : public ompl::base::OptimizationObjective
{
public:
    PathLengthOptimizationObjectiveZPenalized(const ompl::base::SpaceInformationPtr &si) : 
        ompl::base::OptimizationObjective(si) {
        description_ = "Path Length - Z Penalized";
        // Setup a default cost-to-go heuristics:
        setCostToGoHeuristic(ompl::base::goalRegionCostToGo);
    }

    ompl::base::Cost stateCost(const ompl::base::State *s) const override {
        return identityCost();
    }

    ompl::base::Cost motionCost(const ompl::base::State *s1, const ompl::base::State *s2) const override {
        // Penalize changes in altitude
        const auto* state1 = s1->as<ompl::base::RealVectorStateSpace::StateType>();
        const auto* state2 = s2->as<ompl::base::RealVectorStateSpace::StateType>();
        return ompl::base::Cost(si_->distance(s1, s2) + 10.0*fabs(state1->values[2] - state2->values[2]));
        return ompl::base::Cost(sqrt(pow(state1->values[0] - state2->values[0], 2) + pow(state1->values[1] - state2->values[1], 2) + 100*pow(state1->values[2] - state2->values[2], 2) ));
        return ompl::base::Cost(si_->distance(s1, s2));
    }

    ompl::base::Cost motionCostHeuristic(const ompl::base::State *s1, const ompl::base::State *s2) const override  {
        return motionCost(s1, s2);
    }

    ompl::base::InformedSamplerPtr allocInformedStateSampler(const ompl::base::ProblemDefinitionPtr &probDefn,
                                                unsigned int maxNumberCalls) const override
    {
        // Make the direct path-length informed sampler and return. If OMPL was compiled with Eigen, a direct version is
        // available, if not a rejection-based technique can be used
        return std::make_shared<ompl::base::PathLengthDirectInfSampler>(probDefn, maxNumberCalls);
    }
};

ob::OptimizationObjectivePtr getPathLengthObjective(const ob::SpaceInformationPtr& si);
ob::OptimizationObjectivePtr getPathLengthObjectiveZPenalized(const ob::SpaceInformationPtr& si);
ob::OptimizationObjectivePtr getBalancedObjective3(const ob::SpaceInformationPtr& si);

ob::OptimizationObjectivePtr getThresholdPathLengthObj(const ob::SpaceInformationPtr& si);

ob::OptimizationObjectivePtr getClearanceObjective(const ob::SpaceInformationPtr& si);

ob::OptimizationObjectivePtr getBalancedObjective1(const ob::SpaceInformationPtr& si);

ob::OptimizationObjectivePtr getBalancedObjective2(const ob::SpaceInformationPtr& si);

ob::OptimizationObjectivePtr getPathLengthObjWithCostToGo(const ob::SpaceInformationPtr& si);

ob::PlannerPtr allocatePlanner(ob::SpaceInformationPtr si, optimalPlanner plannerType)
{
    switch (plannerType)
    {

        case PLANNER_PRMSTAR:
        {
            return std::make_shared<og::PRMstar>(si);
            break;
        }
        case PLANNER_RRTSTAR:
        {
            return std::make_shared<og::RRTstar>(si);
            break;
        }
        default:
        {
            OMPL_ERROR("Planner-type enum is not implemented in allocation function.");
            return ob::PlannerPtr(); // Address compiler warning re: no return value.
            break;
        }
    }
}

ob::OptimizationObjectivePtr allocateObjective(const ob::SpaceInformationPtr& si, planningObjective objectiveType)
{
    switch (objectiveType)
    {
        case OBJECTIVE_PATHCLEARANCE:
            return getClearanceObjective(si);
            break;
        case OBJECTIVE_PATHLENGTH:
            return getPathLengthObjective(si);
            break;
        case OBJECTIVE_THRESHOLDPATHLENGTH:
            return getThresholdPathLengthObj(si);
            break;
        case OBJECTIVE_WEIGHTEDCOMBO:
            //return getBalancedObjective1(si);
            //return getBalancedObjective2(si);
            return getBalancedObjective3(si);
            break;
        default:
            OMPL_ERROR("Optimization-objective enum is not implemented in allocation function.");
            return ob::OptimizationObjectivePtr();
            break;
    }
}


/** Returns a structure representing the optimization objective to use
    for optimal motion planning. This method returns an objective
    which attempts to minimize the length in configuration space of
    computed paths. */
ob::OptimizationObjectivePtr getPathLengthObjective(const ob::SpaceInformationPtr& si)
{
    return std::make_shared<ob::PathLengthOptimizationObjective>(si);
}

ob::OptimizationObjectivePtr getPathLengthObjectiveZPenalized(const ob::SpaceInformationPtr& si) 
{
    return std::make_shared<PathLengthOptimizationObjectiveZPenalized>(si);
}

/** Returns an optimization objective which attempts to minimize path
    length that is satisfied when a path of length shorter than 1.51
    is found. */
ob::OptimizationObjectivePtr getThresholdPathLengthObj(const ob::SpaceInformationPtr& si)
{
    auto obj(std::make_shared<ob::PathLengthOptimizationObjective>(si));
    obj->setCostThreshold(ob::Cost(1.51));
    return obj;
}

/** Defines an optimization objective which attempts to steer the
    robot away from obstacles. To formulate this objective as a
    minimization of path cost, we can define the cost of a path as a
    summation of the costs of each of the states along the path, where
    each state cost is a function of that state's clearance from
    obstacles.

    The class StateCostIntegralObjective represents objectives as
    summations of state costs, just like we require. All we need to do
    then is inherit from that base class and define our specific state
    cost function by overriding the stateCost() method.
 */
class ClearanceObjective : public ob::StateCostIntegralObjective
{
public:
    ClearanceObjective(const ob::SpaceInformationPtr& si) :
        ob::StateCostIntegralObjective(si, true)
    {
    }

    // Our requirement is to maximize path clearance from obstacles,
    // but we want to represent the objective as a path cost
    // minimization. Therefore, we set each state's cost to be the
    // reciprocal of its clearance, so that as state clearance
    // increases, the state cost decreases.
    ob::Cost stateCost(const ob::State* s) const override
    {
        return ob::Cost(1 / (si_->getStateValidityChecker()->clearance(s) +
            std::numeric_limits<double>::min()));
    }
};

/** Return an optimization objective which attempts to steer the robot
    away from obstacles. */
ob::OptimizationObjectivePtr getClearanceObjective(const ob::SpaceInformationPtr& si)
{
    return std::make_shared<ClearanceObjective>(si);
}

/** Create an optimization objective which attempts to optimize both
    path length and clearance. We do this by defining our individual
    objectives, then adding them to a MultiOptimizationObjective
    object. This results in an optimization objective where path cost
    is equivalent to adding up each of the individual objectives' path
    costs.

    When adding objectives, we can also optionally specify each
    objective's weighting factor to signify how important it is in
    optimal planning. If no weight is specified, the weight defaults to
    1.0.
*/
ob::OptimizationObjectivePtr getBalancedObjective1(const ob::SpaceInformationPtr& si)
{
    auto lengthObj(std::make_shared<ob::PathLengthOptimizationObjective>(si));
    auto clearObj(std::make_shared<ClearanceObjective>(si));
    auto opt(std::make_shared<ob::MultiOptimizationObjective>(si));
    // opt->addObjective(lengthObj, 10.0);
    // opt->addObjective(clearObj, 1.0);
    opt->addObjective(lengthObj, 1.0);
    opt->addObjective(clearObj, 10.0);

    return ob::OptimizationObjectivePtr(opt);
}


ob::OptimizationObjectivePtr getBalancedObjective3(const ob::SpaceInformationPtr& si) 
{
    auto lengthObj(std::make_shared<PathLengthOptimizationObjectiveZPenalized>(si));
    auto clearObj(std::make_shared<ClearanceObjective>(si));
    auto opt(std::make_shared<ob::MultiOptimizationObjective>(si));
    // opt->addObjective(lengthObj, 10.0);
    // opt->addObjective(clearObj, 1.0);
    opt->addObjective(lengthObj, 1.0);
    opt->addObjective(clearObj, 10.0);

    return ob::OptimizationObjectivePtr(opt);
}

/** Create an optimization objective equivalent to the one returned by
    getBalancedObjective1(), but use an alternate syntax.
 */
ob::OptimizationObjectivePtr getBalancedObjective2(const ob::SpaceInformationPtr& si)
{
    auto lengthObj(std::make_shared<ob::PathLengthOptimizationObjective>(si));
    auto clearObj(std::make_shared<ClearanceObjective>(si));

    //return 10.0*lengthObj + clearObj;
    return lengthObj + 10.0*clearObj;
}

/** Create an optimization objective for minimizing path length, and
    specify a cost-to-go heuristic suitable for this optimal planning
    problem. */
ob::OptimizationObjectivePtr getPathLengthObjWithCostToGo(const ob::SpaceInformationPtr& si)
{
    auto obj(std::make_shared<ob::PathLengthOptimizationObjective>(si));
    obj->setCostToGoHeuristic(&ob::goalRegionCostToGo);
    return obj;
}

/** Parse the command line arguments into a string for an output file and the planner/optimization types */
bool argParse(int argc, char** argv, double* runTimePtr, optimalPlanner *plannerPtr, planningObjective *objectivePtr, std::string *outputFilePtr, std::string *p_bt_file_rel_path)
{
    namespace bpo = boost::program_options;

    // Declare the supported options.
    bpo::options_description desc("Allowed options");
    desc.add_options()
        ("help,h", "produce help message")
        ("runtime,t", bpo::value<double>()->default_value(1.0), "(Optional) Specify the runtime in seconds. Defaults to 1 and must be greater than 0.")
        ("planner,p", bpo::value<std::string>()->default_value("RRTstar"), "(Optional) Specify the optimal planner to use, defaults to RRTstar if not given. Valid options are BFMTstar, BITstar, CForest, FMTstar, InformedRRTstar, PRMstar, RRTstar, and SORRTstar.") //Alphabetical order
        ("objective,o", bpo::value<std::string>()->default_value("PathLength"), "(Optional) Specify the optimization objective, defaults to PathLength if not given. Valid options are PathClearance, PathLength, ThresholdPathLength, and WeightedLengthAndClearanceCombo.") //Alphabetical order
        ("bt_file,b", bpo::value<std::string>()->default_value("power_plant.bt"), "Specify octomap binary file (inside the dla2_path_planner/maps folder) to be used as obstacle map.")
        ("file,f", bpo::value<std::string>()->default_value(""), "(Optional) Specify an output path for the found solution path.")
        ("info,i", bpo::value<unsigned int>()->default_value(0u), "(Optional) Set the OMPL log level. 0 for WARN, 1 for INFO, 2 for DEBUG. Defaults to WARN.");
    bpo::variables_map vm;
    bpo::store(bpo::parse_command_line(argc, argv, desc), vm);
    bpo::notify(vm);

    // Check if the help flag has been given:
    if (vm.count("help") != 0u)
    {
        std::cout << desc << std::endl;
        // return false; // JP: Commented to achieve default behavior
    }

    // Set the log-level
    unsigned int logLevel = vm["info"].as<unsigned int>();

    // Switch to setting the log level:
    if (logLevel == 0u)
    {
        ompl::msg::setLogLevel(ompl::msg::LOG_WARN);
    }
    else if (logLevel == 1u)
    {
        ompl::msg::setLogLevel(ompl::msg::LOG_INFO);
    }
    else if (logLevel == 2u)
    {
        ompl::msg::setLogLevel(ompl::msg::LOG_DEBUG);
    }
    else
    {
        std::cout << "Invalid log-level integer." << std::endl << std::endl << desc << std::endl;
        return false;
    }

    // Get the runtime as a double
    *runTimePtr = vm["runtime"].as<double>();

    // Sanity check
    if (*runTimePtr <= 0.0)
    {
        std::cout << "Invalid runtime." << std::endl << std::endl << desc << std::endl;
        return false;
    }

    // Get the specified planner as a string
    std::string plannerStr = vm["planner"].as<std::string>();

    // Map the string to the enum
    if (boost::iequals("BFMTstar", plannerStr))
    {
        *plannerPtr = PLANNER_BFMTSTAR;
    }
    else if (boost::iequals("BITstar", plannerStr))
    {
        *plannerPtr = PLANNER_BITSTAR;
    }
    else if (boost::iequals("CForest", plannerStr))
    {
        *plannerPtr = PLANNER_CFOREST;
    }
    else if (boost::iequals("FMTstar", plannerStr))
    {
        *plannerPtr = PLANNER_FMTSTAR;
    }
    else if (boost::iequals("InformedRRTstar", plannerStr))
    {
        *plannerPtr = PLANNER_INF_RRTSTAR;
    }
    else if (boost::iequals("PRMstar", plannerStr))
    {
        *plannerPtr = PLANNER_PRMSTAR;
    }
    else if (boost::iequals("RRTstar", plannerStr))
    {
        *plannerPtr = PLANNER_RRTSTAR;
    }
    else if (boost::iequals("SORRTstar", plannerStr))
    {
        *plannerPtr = PLANNER_SORRTSTAR;
    }
    else
    {
        std::cout << "Invalid planner string." << std::endl << std::endl << desc << std::endl;
        return false;
    }

    // Get the specified objective as a string
    std::string objectiveStr = vm["objective"].as<std::string>();

    // Map the string to the enum
    if (boost::iequals("PathClearance", objectiveStr))
    {
        *objectivePtr = OBJECTIVE_PATHCLEARANCE;
    }
    else if (boost::iequals("PathLength", objectiveStr))
    {
        *objectivePtr = OBJECTIVE_PATHLENGTH;
    }
    else if (boost::iequals("ThresholdPathLength", objectiveStr))
    {
        *objectivePtr = OBJECTIVE_THRESHOLDPATHLENGTH;
    }
    else if (boost::iequals("WeightedLengthAndClearanceCombo", objectiveStr))
    {
        *objectivePtr = OBJECTIVE_WEIGHTEDCOMBO;
    }
    else
    {
        std::cout << "Invalid objective string." << std::endl << std::endl << desc << std::endl;
        return false;
    }

    // Get the output file string and store it in the return pointer
    *outputFilePtr = vm["file"].as<std::string>();

    // Get the bt_file_rel_path file string and store it in the return pointer
    *p_bt_file_rel_path = vm["bt_file"].as<std::string>();

    // Looks like we parsed the arguments successfully
    return true;
}

#endif // DLA2_PATH_PLANNER_HELPER_FUNCTIONS_H_
