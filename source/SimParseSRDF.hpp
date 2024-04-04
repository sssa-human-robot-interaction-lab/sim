#ifndef SIM_PARSE_SRDF_HPP
#define SIM_PARSE_SRDF_HPP

#include <srdfdom/model.h>

namespace sim

{

  static std::map<std::string, unsigned int> sMask;

  bool SimLinkHasCollision(const urdf::LinkConstSharedPtr link)
  {
    return link->collision != nullptr || link->collision_array.size();
  }

  std::string SimGetParentWithCollision(const urdf::LinkConstSharedPtr link)
  {
    if(SimLinkHasCollision(link))
    {
      return link->name;
    }
    return SimGetParentWithCollision(link->getParent());
  }

  void SimGetChildsWithCollision(const urdf::LinkConstSharedPtr link, std::vector<std::string>* links)
  {
    for (unsigned int i = 0; i < link->child_links.size(); i++)
    {
      if(SimLinkHasCollision(link->child_links[i]))
      {
        links->push_back(link->child_links[i]->name);
      }
      SimGetChildsWithCollision(link->child_links[i], links);
    }
  }

  int SimGetParentCollisionMask(const urdf::ModelInterface& urdf_model, urdf::LinkConstSharedPtr link)
  {
    if(sMask.find(link->getParent()->name) == sMask.end())
    {
      SimGetParentCollisionMask(urdf_model, link->getParent());
    }
    return sMask[link->getParent()->name];
  }

  void SimParseSRDF(const urdf::ModelInterface& urdf_model, srdf::Model srdf_model, std::vector<std::string> fixed_frames, std::vector<std::string> end_effectors, std::vector<urdf::LinkConstSharedPtr> all_chain_links)
  {

    std::vector<srdf::Model::CollisionPair> pairs = srdf_model.getDisabledCollisionPairs();

    unsigned int c = 0;
    std::string link;

    for (unsigned int i = 0; i < pairs.size(); i++)
    {
      if(pairs[i].reason_ == "Adjacent")
        continue;

      if(pairs[i].link1_ != link)
      {
        link = pairs[i].link1_;
        c++;
      }

      if (sMask.find(link) == sMask.end())
      {
        sMask[pairs[i].link1_] = c;
        sMask[pairs[i].link2_] = c;
      }
      else
      {
        sMask[pairs[i].link2_] = sMask[pairs[i].link1_];
      }
      
    }

    for (auto it = fixed_frames.begin(); it != fixed_frames.end(); ++it)
    {
      if(sMask.find(*it) == sMask.end())
      {
        auto link_it = urdf_model.getLink(*it);
        auto child_it = std::find_if(link_it->child_links.begin(), link_it->child_links.end(), [](urdf::LinkConstSharedPtr link) { return SimLinkHasCollision(link); });
        if (child_it != link_it->child_links.end())
        {
          sMask[*it] = sMask[(*child_it)->name];
          sMask[link_it->getParent()->name] = sMask[*it];
        }
      }
    }

    for (auto it = end_effectors.begin(); it != end_effectors.end(); ++it)
    {
      std::vector<std::string> links;
      SimGetChildsWithCollision(urdf_model.getLink(*it), &links);
      std::string parent = SimGetParentWithCollision(urdf_model.getLink(*it));
      for (auto it2 = links.begin(); it2 != links.end(); ++it2)
      {
        if(sMask.find(*it2) == sMask.end())
        {
          sMask[*it2] = sMask[parent];
        }
      }
    }

    for (auto it = all_chain_links.begin(); it != all_chain_links.end(); ++it)
    {
      if(sMask.find((*it)->name) == sMask.end())
      {
        c++;
        sMask[(*it)->name] = c;
      }
    }

  }

} // namespace sim

#endif // SIM_PARSE_SRDF_HPP