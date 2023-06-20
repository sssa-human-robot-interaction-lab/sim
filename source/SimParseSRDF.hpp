#ifndef SIM_PARSE_SRDF_HPP
#define SIM_PARSE_SRDF_HPP

#include <srdfdom/model.h>

namespace sim

{

  static std::map<std::string, unsigned int> sMask;

  void SimParseSRDF(const urdf::ModelInterface& urdf_model, const char* srdf_filename)
  {
    srdf::Model srdf_model;
    srdf_model.initFile(urdf_model, srdf_filename);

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

  }


} // namespace sim

#endif // SIM_PARSE_SRDF_HPP