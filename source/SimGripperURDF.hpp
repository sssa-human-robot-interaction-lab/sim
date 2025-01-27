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
                    PxTransform pose = origin * SimROSMsgToPx(link->child_links[i]->parent_joint->parent_to_joint_origin_transform);
                    SimInsertSubgroupLinkShape(link->child_links[i], link_map, parent, pose);
                    SimInsertSubgroupLinksUntilRevolute(link->child_links[i], revolute_joints, link_map, parent, pose);
                }
            }
        }
    }

    void SimInsertSubgroupLinksAfterRevolute(urdf::LinkConstSharedPtr link, std::map<std::string, PxRigidActor*> aggregate_map, std::string parent, PxTransform origin = PxTransform(PxIdentity))
    {
        PxTransform pose = origin * SimROSMsgToPx(link->parent_joint->parent_to_joint_origin_transform) ;
        SimInsertSubgroupLinkShape(link, aggregate_map, parent, pose);
        for (auto child_link : link->child_links)
        {
            SimInsertSubgroupLinksAfterRevolute(child_link, aggregate_map, parent, pose);
        }
    }

    PxTransform SimGetRevoluteJointOrigin(std::string joint_name, std::string parent, urdf::Model urdf_model , PxTransform origin = PxTransform(PxIdentity))
    {
        if (urdf_model.getJoint(joint_name)->parent_link_name != parent)
        {
            origin = SimGetRevoluteJointOrigin(urdf_model.getLink(urdf_model.getJoint(joint_name)->parent_link_name)->parent_joint->name, parent, urdf_model, origin);
        }
        else
        {
            origin = SimROSMsgToPx(urdf_model.getLink(urdf_model.getJoint(joint_name)->child_link_name)->parent_joint->parent_to_joint_origin_transform) * origin;
        }
        return origin;
    }

    SimGripperData* SimInitGripperAggregate(PxAggregate* aggregate, urdf::Model urdf_model, std::string end_effector, std::map<std::string, PxArticulationLink*> link_map, std::vector<urdf::LinkConstSharedPtr> chain_links)
    {
        std::string parent = SimGetParentCollisionChainLink(urdf_model.getLink(end_effector), chain_links)->name;

        std::vector<urdf::JointConstSharedPtr> revolute_joints;

        SimInsertSubgroupLinksUntilRevolute(urdf_model.getLink(end_effector), &revolute_joints, link_map, parent);

        std::map<std::string, PxRigidActor*> aggregate_map;
        std::map<std::string, SimGripperLink*> gripper_map;

        PxAggregate* gripper_aggregate = gPhysics->createAggregate(32, 32, PxGetAggregateFilterHint(PxAggregateType::eGENERIC, false));

        for (auto joint : revolute_joints)
        {
            aggregate_map[joint->name] = gPhysics->createRigidDynamic(PxTransform(PxIdentity));
            aggregate_map[joint->name]->setName(joint->name.c_str());
            SimInsertSubgroupLinksAfterRevolute(urdf_model.getLink(joint->child_link_name), aggregate_map, joint->name);
            PxTransform origin = SimGetRevoluteJointOrigin(joint->name, end_effector, urdf_model);
            PxFixedJointCreate(*gPhysics, link_map[parent], origin, aggregate_map[joint->name], PxTransform(PxIdentity));
            gripper_aggregate->addActor(*aggregate_map[joint->name]);
            gripper_map[joint->name] = new SimGripperLink(joint->name, aggregate_map[joint->name], origin);
        }

        gScene->addAggregate(*gripper_aggregate);

        return new SimGripperData(gripper_map, link_map[parent]);

    }
                        
} // namespace sim

#endif // SIM_GRIPPER_HPP