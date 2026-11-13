#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/ode/ODECollision.hh>
#include <gazebo/common/common.hh>

#include <boost/pointer_cast.hpp>
#include <functional>
#include <string>
#include <vector>

namespace gazebo
{
class DelayedPlantSelfCollision : public WorldPlugin
{
  static constexpr unsigned int kPlantBit = 0x00010000;
public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override
  {
    this->world = world;
    this->modelName = sdf->Get<std::string>("model_name");
    this->delaySeconds = sdf->Get<double>("delay_seconds");
    this->updateConnection = event::Events::ConnectWorldUpdateBegin(
        std::bind(&DelayedPlantSelfCollision::OnUpdate, this));
  }

private:
  struct SavedCollision
  {
    physics::CollisionPtr collision;
    unsigned int categoryBits;
    unsigned int collideBits;
  };

  void OnUpdate()
  {
    if (!this->initialized)
    {
      auto model = this->world->ModelByName(this->modelName);
      if (!model)
        return;

      // Keep link_0 (the box) available to support the other plant links.
      for (const auto &link : model->GetLinks())
      {
        for (const auto &collision : link->GetCollisions())
        {
          auto odeCollision = boost::dynamic_pointer_cast<physics::ODECollision>(collision);
          if (!odeCollision)
          {
            gzerr << "Delayed self-collision requires ODE physics\n";
            this->updateConnection.reset();
            return;
          }
          const auto geom = odeCollision->GetCollisionId();
          this->saved.push_back({collision,
                                 static_cast<unsigned int>(dGeomGetCategoryBits(geom)),
                                 static_cast<unsigned int>(dGeomGetCollideBits(geom))});
          if (link->GetName() == "link_0")
          {
            collision->SetCollideBits(this->saved.back().collideBits | kPlantBit);
          }
          else
          {
            collision->SetCategoryBits(kPlantBit);
            collision->SetCollideBits(GZ_ALL_COLLIDE & ~kPlantBit);
          }
        }
      }
      this->initialized = true;
      this->startTime = this->world->SimTime();
      gzmsg << "Plant self-collision disabled for " << this->delaySeconds
            << " simulation seconds on " << this->modelName << "\n";
    }

    if ((this->world->SimTime() - this->startTime).Double() < this->delaySeconds)
      return;

    for (const auto &entry : this->saved)
    {
      entry.collision->SetCategoryBits(entry.categoryBits);
      entry.collision->SetCollideBits(entry.collideBits);
    }
    this->updateConnection.reset();
    gzmsg << "Plant self-collision restored on " << this->modelName << "\n";
  }

  physics::WorldPtr world;
  event::ConnectionPtr updateConnection;
  common::Time startTime;
  std::string modelName;
  double delaySeconds = 0;
  bool initialized = false;
  std::vector<SavedCollision> saved;
};
GZ_REGISTER_WORLD_PLUGIN(DelayedPlantSelfCollision)
}
