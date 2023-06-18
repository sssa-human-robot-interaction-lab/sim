#define RENDER_SNIPPET

#include "../source/SimAPI.h"

int main(int argc, const char ** argv)
{
  initPhysics(true);

  gArticulation = gPhysics->createArticulationReducedCoordinate();
  gArticulation->setArticulationFlags(PxArticulationFlag::eFIX_BASE);

  urdf::Model model;
  model.initFile("../resources/urdf/robot.urdf");

  std::vector<urdf::LinkSharedPtr> links;
  model.getLinks(links);

  std::map<std::string, PxArticulationLink*> it;
  it[model.getRoot()->name] = gArticulation->createLink(NULL, PxTransform(PxIdentity));

  for (unsigned int i = 0; i < links.size(); i++)
  {
    sim::SimInsertLink(links[i], it);  
  }

  gLink = it["tool0"];

  gPose = new PxTransform(PxIdentity);
  gPose->p.x = 0.5f;
  gPose->p.y = 0.0f;
  gPose->p.z = 0.0f;

  gScene->addArticulation(*gArticulation);

  snippetMain(argc, argv);

}
