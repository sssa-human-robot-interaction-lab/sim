// Copyright 2026 Mattia Penzotti

// SPDX-License-Identifier: Apache-2.0

#ifndef SIM_GRIPPER_HPP
#define SIM_GRIPPER_HPP

#include "SimParseURDF.hpp"

namespace sim
{
    template <class PxLink>
    void SimInsertSubgroupLinksUntilRevolute(urdf::LinkConstSharedPtr link, std::vector<urdf::JointConstSharedPtr>* revolute_joints, PxLink* parent, std::map<std::string, double> disabled_joints, PxTransform origin = PxTransform(PxIdentity))
    {
        for (unsigned int i = 0; i < link->child_links.size(); i++)
        {
            if (link->child_links[i]->parent_joint->type == urdf::Joint::REVOLUTE && disabled_joints.find(link->child_links[i]->parent_joint->name) == disabled_joints.end())
            {
                revolute_joints->push_back(link->child_links[i]->parent_joint);
            }
            else
            {       
                if (link->child_links[i]->parent_joint->type == urdf::Joint::FIXED || disabled_joints.find(link->child_links[i]->parent_joint->name) != disabled_joints.end())                    
                {
                    PxTransform pose = origin * SimROSMsgToPx(link->child_links[i]->parent_joint->parent_to_joint_origin_transform);
                    if (disabled_joints.find(link->child_links[i]->parent_joint->name) != disabled_joints.end())
                    {
                        PxReal angle = disabled_joints[link->child_links[i]->parent_joint->name] * link->child_links[i]->parent_joint->axis.z;
                        pose = pose * PxTransform(PxQuat(angle, PxVec3(0, 0, 1)));
                    }
                    SimInsertSubgroupLinkShape(link->child_links[i], parent, pose);
                    SimInsertSubgroupLinksUntilRevolute(link->child_links[i], revolute_joints, parent, disabled_joints, pose);
                }
            }
        }
    }

    template <class PxLink>
    void SimInsertSubgroupLinksAfterRevolute(urdf::LinkConstSharedPtr link, PxLink* parent, PxTransform origin = PxTransform(PxIdentity))
    {
        SimInsertSubgroupLinkShape(link, parent, origin);
        for (auto child_link : link->child_links)
        {
            PxTransform pose = origin * SimROSMsgToPx(child_link->parent_joint->parent_to_joint_origin_transform);
            SimInsertSubgroupLinksAfterRevolute(child_link, parent, pose);
        }
    }

    PxTransform SimGetRevoluteJointOrigin(std::string joint_name, std::string parent, urdf::Model urdf_model , PxTransform origin = PxTransform(PxIdentity))
    {
        urdf::JointConstSharedPtr joint = urdf_model.getJoint(joint_name);
        origin = SimROSMsgToPx(joint->parent_to_joint_origin_transform) * origin;
        if (joint->parent_link_name == parent)
        {
            return origin;
        }
        return SimGetRevoluteJointOrigin(urdf_model.getLink(joint->parent_link_name)->parent_joint->name, parent, urdf_model, origin);
    }

    SimGripperData* SimInitGripperAggregate(urdf::Model urdf_model, std::string end_effector, std::map<std::string, PxArticulationLink*> link_map, std::vector<urdf::LinkConstSharedPtr> chain_links, std::map<std::string, double> disabled_joints, std::map<std::string, SimUserJointLimits*> limited_joints)
    {
        std::string parent = SimGetParentCollisionChainLink(urdf_model.getLink(end_effector), chain_links)->name;

        std::vector<urdf::JointConstSharedPtr> revolute_joints;
        std::map<std::string, PxArticulationLink*> aggregate_map;

        PxAggregate* gripper_aggregate = gPhysics->createAggregate(32, 32, PxGetAggregateFilterHint(PxAggregateType::eGENERIC, false));
        
        PxArticulationReducedCoordinate* gripper = gPhysics->createArticulationReducedCoordinate();
        gripper->setArticulationFlag(PxArticulationFlag::eDISABLE_SELF_COLLISION, true);
        gripper->setSolverIterationCounts(1U,1U);
        
        PxArticulationLink* gripper_base = gripper->createLink(NULL, PxTransform(PxIdentity));
        PxFixedJoint* fixed_joint = PxFixedJointCreate(*gPhysics, gripper_base, PxTransform(PxIdentity), link_map[parent], PxTransform(PxIdentity));

        SimInsertSubgroupLinksUntilRevolute(urdf_model.getLink(parent), &revolute_joints, gripper_base, disabled_joints);

        for (auto joint : revolute_joints)
        {
            PxTransform axis = PxTransform(PxQuat(PxHalfPi*joint->axis.z - PxHalfPi, PxVec3(0, 1, 0)));
            aggregate_map[joint->name] = gripper->createLink(gripper_base, PxTransform(PxIdentity));
            aggregate_map[joint->name]->setName(joint->name.c_str());
            
            SimInsertSubgroupLinksAfterRevolute(urdf_model.getLink(joint->child_link_name), aggregate_map[joint->name], axis);
            PxVec3 null(0.f); PxRigidBodyExt::updateMassAndInertia(*aggregate_map[joint->name], 1.f, &null);
            PxTransform origin = SimGetRevoluteJointOrigin(joint->name, parent, urdf_model);

            PxArticulationJointReducedCoordinate* revolute_joint = aggregate_map[joint->name]->getInboundJoint();
            revolute_joint->setParentPose(origin*axis);
            revolute_joint->setJointType(PxArticulationJointType::eREVOLUTE_UNWRAPPED);
            revolute_joint->setMotion(PxArticulationAxis::eSWING2, PxArticulationMotion::eLIMITED);
            
            PxJointAngularLimitPair limit = PxJointAngularLimitPair(joint->limits->lower, joint->limits->upper);
            if (limited_joints.find(joint->name) != limited_joints.end()) 
            {
                limited_joints[joint->name]->update(&limit);
            }
            revolute_joint->setLimit(PxArticulationAxis::eSWING2, limit.lower, limit.upper);      
            revolute_joint->setMaxJointVelocity(joint->limits->velocity);

            if (joint->mimic == nullptr)
            {
                revolute_joint->setDrive(PxArticulationAxis::eSWING2, 0.f, 0.f, joint->limits->effort, PxArticulationDriveType::eFORCE);
                gRevoluteJoints->emplace(joint->name, SimRevoluteJoint(joint->name, revolute_joint, gRevoluteJoints->size()));
            }   
            else 
            {
                revolute_joint->setDrive(PxArticulationAxis::eSWING2, 0.f, 0.f, joint->limits->effort, PxArticulationDriveType::eNONE);
            }
        }

        for (auto joint : revolute_joints | boost::adaptors::filtered([](urdf::JointConstSharedPtr joint){return joint->mimic != nullptr;}))
        { 
            PxGearJoint* gear_joint = PxGearJointCreate(*gPhysics, aggregate_map[joint->mimic->joint_name], PxTransform(PxIdentity)*PxTransform(PxQuat(PxHalfPi, PxVec3(0, 1, 0))), aggregate_map[joint->name], PxTransform(PxIdentity)*PxTransform(PxQuat(PxHalfPi, PxVec3(0, 1, 0))));
            gear_joint->setHinges(aggregate_map[joint->mimic->joint_name]->getInboundJoint(), aggregate_map[joint->name]->getInboundJoint());
            gear_joint->setGearRatio(-joint->mimic->multiplier);
            gRevoluteJoints->at(joint->mimic->joint_name).mimic.push_back(aggregate_map[joint->name]->getInboundJoint());
        }

        for (auto joint : disabled_joints)
        {
            gRevoluteJoints->emplace(joint.first, SimRevoluteJoint(joint.first, joint.second, gRevoluteJoints->size()));
        }

        gripper_aggregate->addArticulation(*gripper);
        gScene->addAggregate(*gripper_aggregate);

        return new SimGripperData(gripper, link_map[parent], fixed_joint);

    }
                        
} // namespace sim

#endif // SIM_GRIPPER_HPP