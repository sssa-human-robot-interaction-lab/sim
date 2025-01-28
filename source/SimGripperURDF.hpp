#ifndef SIM_GRIPPER_HPP
#define SIM_GRIPPER_HPP

#include "SimParseURDF.hpp"

namespace sim
{

    void SimInsertSubgroupLinksUntilRevolute(urdf::LinkConstSharedPtr link, std::vector<urdf::JointConstSharedPtr>* revolute_joints, std::map<std::string, PxArticulationLink*>& link_map, std::string parent, std::map<std::string, double> disabled_joints, PxTransform origin = PxTransform(PxIdentity))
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
                    SimInsertSubgroupLinkShape(link->child_links[i], link_map, parent, pose);
                    SimInsertSubgroupLinksUntilRevolute(link->child_links[i], revolute_joints, link_map, parent, disabled_joints, pose);
                }
            }
        }
    }

    void SimInsertSubgroupLinksAfterRevolute(urdf::LinkConstSharedPtr link, std::map<std::string, PxRigidActor*> aggregate_map, std::string parent, PxTransform origin = PxTransform(PxIdentity))
    {
        SimInsertSubgroupLinkShape(link, aggregate_map, parent, origin*PxTransform(PxQuat(PxHalfPi, PxVec3(0, -1, 0))));
        for (auto child_link : link->child_links)
        {
            PxTransform pose = origin * SimROSMsgToPx(child_link->parent_joint->parent_to_joint_origin_transform);
            SimInsertSubgroupLinksAfterRevolute(child_link, aggregate_map, parent, pose);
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

    SimGripperData* SimInitGripperAggregate(PxAggregate* aggregate, urdf::Model urdf_model, std::string end_effector, std::map<std::string, PxArticulationLink*> link_map, std::vector<urdf::LinkConstSharedPtr> chain_links, std::map<std::string, double> disabled_joints, std::map<std::string, SimUserJointLimits*> limited_joints)
    {
        std::string parent = SimGetParentCollisionChainLink(urdf_model.getLink(end_effector), chain_links)->name;

        std::vector<urdf::JointConstSharedPtr> revolute_joints;

        SimInsertSubgroupLinksUntilRevolute(urdf_model.getLink(parent), &revolute_joints, link_map, parent, disabled_joints);

        std::map<std::string, PxRigidActor*> aggregate_map;
        std::map<std::string, SimGripperLink*> gripper_map;
        std::map<std::string, PxRevoluteJoint*> joint_map;

        PxAggregate* gripper_aggregate = gPhysics->createAggregate(32, 32, PxGetAggregateFilterHint(PxAggregateType::eGENERIC, false));

        for (auto joint : revolute_joints)
        {
            aggregate_map[joint->name] = gPhysics->createRigidDynamic(PxTransform(PxIdentity));
            aggregate_map[joint->name]->setName(joint->name.c_str());
            
            SimInsertSubgroupLinksAfterRevolute(urdf_model.getLink(joint->child_link_name), aggregate_map, joint->name);
            PxTransform origin = SimGetRevoluteJointOrigin(joint->name, parent, urdf_model)*PxTransform(PxQuat(PxHalfPi, PxVec3(0, 1, 0)));

            PxRevoluteJoint* revolute_joint = PxRevoluteJointCreate(*gPhysics, aggregate_map[joint->name], PxTransform(PxIdentity), link_map[parent], origin);
            revolute_joint->setInvMassScale1(0.0f);
            revolute_joint->setInvInertiaScale1(0.0f);
            PxJointAngularLimitPair limit = PxJointAngularLimitPair(joint->limits->lower, joint->limits->upper);
            if (limited_joints.find(joint->name) != limited_joints.end()) 
            {
                limited_joints[joint->name]->update(&limit);
            }
            revolute_joint->setLimit(limit);
            revolute_joint->setRevoluteJointFlag(PxRevoluteJointFlag::eLIMIT_ENABLED, true);
            
            joint_map[joint->name] = revolute_joint;
            
            if (joint->mimic == nullptr)
            {
                revolute_joint->setRevoluteJointFlag(PxRevoluteJointFlag::eDRIVE_ENABLED, true);
                gRevoluteJoints->emplace(joint->name, SimRevoluteJoint(joint->name, revolute_joint, gRevoluteJoints->size()));
            }
            
            gripper_aggregate->addActor(*aggregate_map[joint->name]);
            gripper_map[joint->name] = new SimGripperLink(joint->name, aggregate_map[joint->name], origin);
        }

        for (auto joint : revolute_joints | boost::adaptors::filtered([](urdf::JointConstSharedPtr joint){return joint->mimic != nullptr;}))
        { 
            PxGearJoint* gear_joint = PxGearJointCreate(*gPhysics, aggregate_map[joint->name], PxTransform(PxIdentity), aggregate_map[joint->mimic->joint_name], PxTransform(PxIdentity));
            gear_joint->setHinges(joint_map[joint->name], joint_map[joint->mimic->joint_name]);
            gear_joint->setGearRatio(-joint->mimic->multiplier);
        }

        gScene->addAggregate(*gripper_aggregate);

        return new SimGripperData(gripper_map, link_map[parent]);

    }
                        
} // namespace sim

#endif // SIM_GRIPPER_HPP