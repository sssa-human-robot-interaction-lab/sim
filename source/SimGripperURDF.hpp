#ifndef SIM_GRIPPER_HPP
#define SIM_GRIPPER_HPP

#include "SimParseURDF.hpp"

namespace sim
{

    void SimInsertSubgroupLinksUntilRevolute(urdf::LinkConstSharedPtr link, std::vector<urdf::JointConstSharedPtr>* revolute_joints, std::map<std::string, PxArticulationLink*>& link_map, std::string parent, PxTransform origin = PxTransform(PxIdentity))
    {
        for (unsigned int i = 0; i < link->child_links.size(); i++)
        {
            if (link->child_links[i]->parent_joint->type == urdf::Joint::REVOLUTE)
            {
                revolute_joints->push_back(link->child_links[i]->parent_joint);
            }
            else
            {       
                if (link->child_links[i]->parent_joint->type == urdf::Joint::FIXED)
                {
                    origin *= SimInsertSubgroupLinkShape(link->child_links[i], link_map, parent);
                    origin *= SimROSMsgToPx(link->child_links[i]->parent_joint->parent_to_joint_origin_transform);
                    gShapes.back()->setLocalPose(origin);
                    SimInsertSubgroupLinksUntilRevolute(link->child_links[i], revolute_joints, link_map, parent, origin);
                }
            }
        }
    }

    void SimInsertSubgroupLinksAfterRevolute(urdf::LinkConstSharedPtr link, std::map<std::string, PxRigidActor*> aggregate_map, std::string parent, PxTransform origin = PxTransform(PxIdentity))
    {
        for (auto child_link : link->child_links)
        {
            origin *= SimInsertSubgroupLinkShape(child_link, aggregate_map, parent);
            origin *= SimROSMsgToPx(child_link->parent_joint->parent_to_joint_origin_transform);
            gShapes.back()->setLocalPose(origin);
            SimInsertSubgroupLinksAfterRevolute(child_link, aggregate_map, parent, origin);
        }
    }

    PxTransform SimGetRevoluteJointOrigin(std::string joint_name, std::string parent, urdf::Model urdf_model)
    {
        PxTransform origin = PxTransform(PxIdentity);
        if (urdf_model.getJoint(joint_name)->parent_link_name != parent)
        {
            origin *= SimROSMsgToPx(urdf_model.getJoint(joint_name)->parent_to_joint_origin_transform);
            origin *= SimGetRevoluteJointOrigin(urdf_model.getLink(urdf_model.getJoint(joint_name)->parent_link_name)->parent_joint->name, parent, urdf_model);
        }
        return origin;
    }

    void SimInitGripperAggregate(urdf::Model urdf_model, std::string parent, std::map<std::string, PxArticulationLink*> link_map)
    {

        std::vector<urdf::JointConstSharedPtr> revolute_joints;

        SimInsertSubgroupLinksUntilRevolute(urdf_model.getLink(parent), &revolute_joints, link_map, parent);

        PxAggregate* aggregate = gPhysics->createAggregate(revolute_joints.size(), PxGetAggregateFilterHint(PxAggregateType::eGENERIC, true));

        std::map<std::string, PxRigidActor*> aggregate_map;
        std::map<std::string, PxRevoluteJoint*> revolute_map;
        std::map<std::string, PxGearJoint*> gear_map;

        for (auto joint : revolute_joints)
        {
            aggregate_map[joint->name] = gPhysics->createRigidDynamic(PxTransform(PxIdentity));
            SimInsertSubgroupLinksAfterRevolute(urdf_model.getLink(joint->child_link_name), aggregate_map, joint->name);
            PxTransform origin = SimGetRevoluteJointOrigin(joint->name, parent, urdf_model);
            PxFixedJointCreate(*gPhysics, link_map[parent], origin, aggregate_map[joint->name], PxTransform(PxIdentity));
            // revolute_map[joint->name] = PxRevoluteJointCreate(*gPhysics, link_map[parent], origin, aggregate_map[joint->name], PxTransform(PxIdentity));
            // revolute_map[joint->name]->setRevoluteJointFlag(PxRevoluteJointFlag::eDRIVE_ENABLED, false);
            aggregate->addActor(*aggregate_map[joint->name]);
            std::cout << SimPxToROSMsg<geometry_msgs::Pose>(aggregate_map[joint->name]->getGlobalPose()) << std::endl;
        }

        gScene->addAggregate(*aggregate);

    }
                        
} // namespace sim

#endif // SIM_GRIPPER_HPP