#include <gazebo/gazebo.hh>
#include <gazebo/common/common.hh>
#include <gazebo/msgs/msgs.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/physics/BoxShape.hh>
#include <gazebo/transport/transport.hh>
#include "pinch_classifier.hh"

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <boost/pointer_cast.hpp>

namespace gazebo
{
class Vx300sPadContacts : public WorldPlugin
{
  struct Pad
  {
    std::string side;
    std::string linkSuffix;
    double xMin, xMax, yPlane, yTolerance, zMin, zMax;
    physics::LinkPtr link;
    std::vector<std::string> collisionNames;
    transport::SubscriberPtr subscriber;
    transport::PublisherPtr publisher;
    double lastLogTime = -1;
    double lastRejectLogTime = -1;
  };

  struct TargetState
  {
    std::array<std::deque<plant2sim::PinchSample>, 2> recent;
    double dwellStart = -1;
    bool announced = false;
  };

public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override
  {
    this->world = world;
    this->modelName = sdf->Get<std::string>("robot_model");
    auto item = sdf->GetElement("pad");
    while (item)
    {
      Pad pad;
      pad.side = item->Get<std::string>("side");
      pad.linkSuffix = item->Get<std::string>("link_suffix");
      pad.xMin = item->Get<double>("x_min");
      pad.xMax = item->Get<double>("x_max");
      pad.yPlane = item->Get<double>("y_plane");
      pad.yTolerance = item->Get<double>("y_tolerance");
      pad.zMin = item->Get<double>("z_min");
      pad.zMax = item->Get<double>("z_max");
      if (pad.xMin >= pad.xMax || pad.zMin >= pad.zMax ||
          pad.yTolerance <= 0 || (pad.side != "left" && pad.side != "right"))
      {
        gzerr << "Invalid VX300S pad region for " << pad.side << "\n";
        return;
      }
      this->pads.push_back(pad);
      item = item->GetNextElement("pad");
    }
    if (this->pads.size() != 2 || this->pads[0].side != "left" ||
        this->pads[1].side != "right")
    {
      gzerr << "VX300S pad contacts need left then right regions\n";
      return;
    }
    if (sdf->HasElement("pinch"))
    {
      auto pinch = sdf->GetElement("pinch");
      this->pinchEnabled = true;
      this->harvestDynamics = pinch->HasElement("harvest_dynamics") &&
          pinch->Get<bool>("harvest_dynamics");
      this->plantModelName = pinch->Get<std::string>("plant_model");
      std::istringstream names(pinch->Get<std::string>("stem_links"));
      std::string name;
      while (names >> name)
        this->eligibleStemNames.insert(name);
      auto &limits = this->pinchLimits;
      limits.maxContactAge = pinch->Get<double>("max_contact_age");
      limits.maxPairSkew = pinch->Get<double>("max_pair_skew");
      limits.maxLongitudinalSeparation = pinch->Get<double>("max_longitudinal_separation");
      limits.maxVerticalSeparation = pinch->Get<double>("max_vertical_separation");
      limits.minPadGap = pinch->Get<double>("min_pad_gap");
      limits.minStemSideMargin = pinch->Get<double>("min_stem_side_margin");
      limits.maxCenterlineDistance = pinch->Get<double>("max_centerline_distance");
      limits.minInwardForce = pinch->Get<double>("min_inward_force");
      limits.minForceAxisFraction = pinch->Get<double>("min_force_axis_fraction");
      limits.maxOpeningSpeed = pinch->Get<double>("max_opening_speed");
      limits.dwellSeconds = pinch->Get<double>("dwell_seconds");
      if (this->plantModelName.empty() || this->eligibleStemNames.empty() ||
          limits.maxContactAge <= 0 || limits.maxPairSkew <= 0 ||
          limits.dwellSeconds <= 0 || limits.minInwardForce < 0 ||
          limits.minForceAxisFraction <= 0 || limits.minForceAxisFraction > 1)
      {
        gzerr << "Invalid VX300S pinch classifier configuration\n";
        return;
      }
    }
    std::cout << "VX300S_PAD_PLUGIN_LOADED model=" << this->modelName << std::endl;
    this->connection = event::Events::ConnectWorldUpdateBegin(
        std::bind(&Vx300sPadContacts::OnUpdate, this));
  }

private:
  static bool EndsWith(const std::string &name, const std::string &suffix)
  {
    return name.size() >= suffix.size() &&
        name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0;
  }

  bool Bind()
  {
    auto robot = this->world->ModelByName(this->modelName);
    if (!robot)
    {
      const double simTime = this->world->SimTime().Double();
      if (this->lastWaitLogTime < 0 || simTime - this->lastWaitLogTime >= 5.0)
      {
        this->lastWaitLogTime = simTime;
        std::cout << "VX300S_PAD_WAITING model=" << this->modelName
                  << " available_models=";
        for (const auto &model : this->world->Models())
          std::cout << model->GetName() << ",";
        std::cout << std::endl;
      }
      return false;
    }
    this->robotModel = robot;
    for (auto &pad : this->pads)
    {
      pad.link.reset();
      pad.collisionNames.clear();
      for (const auto &link : robot->GetLinks())
        if (EndsWith(link->GetName(), pad.linkSuffix))
        {
          if (pad.link)
          {
            gzerr << "Ambiguous finger link suffix " << pad.linkSuffix << "\n";
            return false;
          }
          pad.link = link;
        }
      if (!pad.link)
      {
        gzerr << "Missing VX300S finger link " << pad.linkSuffix << "\n";
        return false;
      }
      for (const auto &collision : pad.link->GetCollisions())
        pad.collisionNames.push_back(collision->GetScopedName());
      if (pad.collisionNames.empty())
      {
        gzerr << "No collision on VX300S finger " << pad.linkSuffix << "\n";
        return false;
      }
    }
    if (this->pinchEnabled)
    {
      auto plant = this->world->ModelByName(this->plantModelName);
      if (!plant)
        return false;
      for (const auto &link : robot->GetLinks())
        if (EndsWith(link->GetName(), "fingers_link"))
          this->gripperFrame = link;
      for (const auto &joint : robot->GetJoints())
      {
        if (EndsWith(joint->GetName(), "left_finger"))
          this->fingerJoints[0] = joint;
        if (EndsWith(joint->GetName(), "right_finger"))
          this->fingerJoints[1] = joint;
      }
      if (!this->gripperFrame || !this->fingerJoints[0] || !this->fingerJoints[1])
      {
        gzerr << "VX300S pinch classifier needs fingers_link and both finger joints\n";
        return false;
      }
      for (const auto &link : plant->GetLinks())
      {
        this->plantLinks[link->GetName()] = link;
        const bool eligible = this->eligibleStemNames.count(link->GetName()) != 0;
        for (const auto &collision : link->GetCollisions())
        {
          this->plantCollisionToLink[collision->GetScopedName()] = link;
          if (eligible)
          {
            auto box = boost::dynamic_pointer_cast<physics::BoxShape>(collision->GetShape());
            if (box && box->Size().Z() > box->Size().X() &&
                box->Size().Z() > box->Size().Y())
              this->stemCollision[link->GetName()] = collision;
          }
        }
      }
      for (const auto &joint : plant->GetJoints())
      {
        auto child = joint->GetChild();
        if (child && this->eligibleStemNames.count(child->GetName()))
          this->parentJointByStem[child->GetName()] = joint;
      }
      if (this->stemCollision.size() != this->eligibleStemNames.size())
      {
        gzerr << "Some configured stem links lack a longitudinal box collision\n";
        return false;
      }
      if (this->harvestDynamics &&
          this->parentJointByStem.size() != this->eligibleStemNames.size())
      {
        gzerr << "Some configured stem links have no parent joint for harvest\n";
        return false;
      }
    }
    this->node.reset(new transport::Node());
    this->node->Init(this->world->Name());
    auto manager = this->world->Physics()->GetContactManager();
    for (size_t index = 0; index < this->pads.size(); ++index)
    {
      auto &pad = this->pads[index];
      const std::string filter = "vx300s_pad_contact_filter_" + pad.side;
      const auto topic = manager->CreateFilter(filter, pad.collisionNames);
      if (index == 0)
        pad.subscriber = this->node->Subscribe(topic, &Vx300sPadContacts::OnLeft, this);
      else
        pad.subscriber = this->node->Subscribe(topic, &Vx300sPadContacts::OnRight, this);
      pad.publisher = this->node->Advertise<msgs::Contacts>(
          "~/vx300s_pad_contacts/" + pad.side);
      std::cout << "VX300S_PAD_READY side=" << pad.side
                << " link=" << pad.link->GetScopedName()
                << " collision=" << pad.collisionNames.front()
                << " topic=~/vx300s_pad_contacts/" << pad.side << std::endl;
    }
    if (this->pinchEnabled)
    {
      this->pinchPublisher = this->node->Advertise<msgs::GzString>(
          "~/vx300s_pad_contacts/pinch");
      std::cout << "VX300S_PINCH_READY plant=" << this->plantModelName
                << " eligible_stems=" << this->eligibleStemNames.size()
                << " dynamics=" << (this->harvestDynamics ? "on" : "off")
                << " topic=~/vx300s_pad_contacts/pinch" << std::endl;
    }
    return true;
  }

  void OnLeft(ConstContactsPtr &message) { this->Queue(0, *message); }
  void OnRight(ConstContactsPtr &message) { this->Queue(1, *message); }

  void Queue(size_t index, const msgs::Contacts &message)
  {
    std::lock_guard<std::mutex> lock(this->queueMutex);
    this->queue.emplace_back(index, message);
  }

  void OnUpdate()
  {
    if (!this->bound)
    {
      this->bound = this->Bind();
      return;
    }
    std::deque<std::pair<size_t, msgs::Contacts>> pending;
    {
      std::lock_guard<std::mutex> lock(this->queueMutex);
      pending.swap(this->queue);
    }
    for (const auto &item : pending)
      this->Process(item.first, item.second);
    if (this->pinchEnabled)
      this->EvaluateCandidates();
  }

  void Process(size_t index, const msgs::Contacts &message)
  {
    auto &pad = this->pads[index];
    const auto pose = pad.link->WorldPose();
    msgs::Contacts accepted;
    accepted.mutable_time()->CopyFrom(message.time());
    for (int i = 0; i < message.contact_size(); ++i)
    {
      const auto &contact = message.contact(i);
      const bool first = std::find(pad.collisionNames.begin(),
          pad.collisionNames.end(), contact.collision1()) != pad.collisionNames.end();
      const bool second = std::find(pad.collisionNames.begin(),
          pad.collisionNames.end(), contact.collision2()) != pad.collisionNames.end();
      if (!first && !second)
        continue;
      msgs::Contact *out = nullptr;
      for (int j = 0; j < contact.position_size(); ++j)
      {
        const auto &point = contact.position(j);
        const ignition::math::Vector3d worldPoint(point.x(), point.y(), point.z());
        const auto local = pose.Rot().RotateVectorReverse(worldPoint - pose.Pos());
        if (local.X() < pad.xMin || local.X() > pad.xMax ||
            std::abs(local.Y() - pad.yPlane) > pad.yTolerance ||
            local.Z() < pad.zMin || local.Z() > pad.zMax)
        {
          const double simTime = this->world->SimTime().Double();
          if (pad.lastRejectLogTime < 0 || simTime - pad.lastRejectLogTime >= 1.0)
          {
            pad.lastRejectLogTime = simTime;
            std::cout << "VX300S_PAD_REJECTED side=" << pad.side
                      << " collision1=" << contact.collision1()
                      << " collision2=" << contact.collision2()
                      << " local_xyz=" << local << " reason=outside_region"
                      << std::endl;
          }
          continue;
        }
        if (!out)
        {
          out = accepted.add_contact();
          out->CopyFrom(contact);
          out->clear_position();
          out->clear_normal();
          out->clear_depth();
          out->clear_wrench();
        }
        out->add_position()->CopyFrom(point);
        if (j < contact.normal_size())
          out->add_normal()->CopyFrom(contact.normal(j));
        if (j < contact.depth_size())
          out->add_depth(contact.depth(j));
        if (j < contact.wrench_size())
          out->add_wrench()->CopyFrom(contact.wrench(j));

        ignition::math::Vector3d fingerForce;
        if (j < contact.wrench_size())
        {
          // The classifier needs the force the finger applies to the stem.
          // Contact messages store one wrench per collision body, so select
          // the stem side of the pair (opposite the finger collision).
          const auto &w = first ? contact.wrench(j).body_2_wrench().force()
                                : contact.wrench(j).body_1_wrench().force();
          fingerForce.Set(w.x(), w.y(), w.z());
        }
        if (this->pinchEnabled)
        {
          const auto &otherCollision = first ? contact.collision2() : contact.collision1();
          const auto found = this->plantCollisionToLink.find(otherCollision);
          if (found == this->plantCollisionToLink.end())
            this->EmitSimpleDiagnostic("other_object", "not_plant", false);
          else if (!this->eligibleStemNames.count(found->second->GetName()))
            this->EmitSimpleDiagnostic(found->second->GetName(), "ineligible_target", false);
          else
          {
            const auto &target = found->second->GetName();
            auto &recent = this->targets[target].recent[index];
            const double contactTime = contact.time().sec() +
                contact.time().nsec() * 1e-9;
            recent.push_back({target, contactTime, worldPoint, fingerForce});
            if (recent.size() > 24)
              recent.pop_front();
          }
        }

        const double simTime = this->world->SimTime().Double();
        if (simTime - pad.lastLogTime >= 1.0 || pad.lastLogTime < 0)
        {
          pad.lastLogTime = simTime;
          const double force = fingerForce.Length();
          std::cout << "VX300S_PAD_CONTACT side=" << pad.side
                    << " collision1=" << contact.collision1()
                    << " collision2=" << contact.collision2()
                    << " world_xyz=" << worldPoint
                    << " local_xyz=" << local
                    << " force_N=" << force
                    << " finger_force_world=" << fingerForce;
          if (j < contact.normal_size())
            std::cout << " world_normal=" << contact.normal(j).x() << ","
                      << contact.normal(j).y() << "," << contact.normal(j).z();
          std::cout << std::endl;
        }
      }
    }
    if (accepted.contact_size())
      pad.publisher->Publish(accepted);
  }

  void EmitDiagnostic(const std::string &target, const std::string &reason,
                      bool accepted, const plant2sim::PinchDecision &decision,
                      double dwellElapsed = 0)
  {
    const double now = this->world->SimTime().Double();
    auto &previous = this->lastDiagnostic[target];
    if (!accepted && !previous.first.empty() && now - previous.second < 0.25)
      return;
    previous = {reason, now};
    std::ostringstream details;
    details << std::setprecision(6)
            << "target=" << target << " reason=" << reason
            << " dwell_s=" << dwellElapsed
            << " pair_skew_s=" << decision.pairSkew
            << " dx_m=" << decision.longitudinalSeparation
            << " dz_m=" << decision.verticalSeparation
            << " pad_gap_m=" << decision.padGap
            << " left_stem_margin_m=" << decision.leftStemMargin
            << " right_stem_margin_m=" << decision.rightStemMargin
            << " centerline_distance_m=" << decision.centerlineDistance
            << " left_inward_N=" << decision.leftInwardForce
            << " right_inward_N=" << decision.rightInwardForce
            << " left_axis_fraction=" << decision.leftAxisFraction
            << " right_axis_fraction=" << decision.rightAxisFraction
            << " loaded_force_fingers=" << decision.loadedForceFingers;
    std::cout << (accepted ? "VX300S_PINCH_ACCEPT " : "VX300S_PINCH_REJECT ")
              << details.str() << std::endl;
    msgs::GzString message;
    message.set_data(std::string(accepted ? "accepted " : "rejected ") + details.str());
    this->pinchPublisher->Publish(message);
  }

  void EmitSimpleDiagnostic(const std::string &target, const std::string &reason,
                            bool accepted)
  {
    this->EmitDiagnostic(target, reason, accepted, plant2sim::PinchDecision());
  }

  void EvaluateCandidates()
  {
    const double now = this->world->SimTime().Double();
    const auto framePose = this->gripperFrame->WorldPose();
    std::string leftOnly;
    std::string rightOnly;
    bool sharedTarget = false;
    for (auto it = this->targets.begin(); it != this->targets.end(); )
    {
      const auto &target = it->first;
      auto &state = it->second;
      for (auto &recent : state.recent)
        while (!recent.empty() &&
               now - recent.front().time > this->pinchLimits.maxContactAge)
          recent.pop_front();
      const bool leftFresh = !state.recent[0].empty();
      const bool rightFresh = !state.recent[1].empty();
      if (!leftFresh && !rightFresh)
      {
        it = this->targets.erase(it);
        continue;
      }
      if (!leftFresh || !rightFresh)
      {
        state.dwellStart = -1;
        state.announced = false;
        if (leftFresh) leftOnly = target;
        if (rightFresh) rightOnly = target;
        this->EmitSimpleDiagnostic(target, "missing_other_pad", false);
        ++it;
        continue;
      }
      sharedTarget = true;
      const auto collision = this->stemCollision.at(target);
      const auto box = boost::dynamic_pointer_cast<physics::BoxShape>(collision->GetShape());
      const auto stemPose = collision->WorldPose();
      const auto axis = stemPose.Rot().RotateVector(ignition::math::Vector3d(0, 0, 1));
      const double halfLength = box->Size().Z() * 0.5;
      plant2sim::PinchDecision decision;
      bool foundInstant = false;
      double bestScore = 1e100;
      const double leftVelocity = this->robotModel->IsStatic() ? 0 :
          this->fingerJoints[0]->GetVelocity(0);
      const double rightVelocity = this->robotModel->IsStatic() ? 0 :
          this->fingerJoints[1]->GetVelocity(0);
      for (const auto &leftWorld : state.recent[0])
        for (const auto &rightWorld : state.recent[1])
      {
        const auto midpoint = (leftWorld.point + rightWorld.point) * 0.5;
        const double along = std::max(-halfLength, std::min(halfLength,
            (midpoint - stemPose.Pos()).Dot(axis)));
        const auto nearestWorld = stemPose.Pos() + axis * along;
        const auto nearestLocal = framePose.Rot().RotateVectorReverse(
            nearestWorld - framePose.Pos());
        auto left = leftWorld;
        auto right = rightWorld;
        for (auto *sample : {&left, &right})
        {
          sample->point = framePose.Rot().RotateVectorReverse(
              sample->point - framePose.Pos());
          sample->fingerForce = framePose.Rot().RotateVectorReverse(sample->fingerForce);
        }
        const auto candidate = plant2sim::EvaluatePinch(left, right, nearestLocal,
            leftVelocity, rightVelocity, now, this->pinchLimits);
        const double score = candidate.longitudinalSeparation +
            candidate.verticalSeparation + candidate.centerlineDistance -
            0.00001 * std::min(candidate.leftInwardForce, candidate.rightInwardForce);
        if ((candidate.instant && !foundInstant) ||
            (candidate.instant == foundInstant && score < bestScore))
        {
          decision = candidate;
          foundInstant = candidate.instant;
          bestScore = score;
        }
      }
      if (!decision.instant)
      {
        state.dwellStart = -1;
        state.announced = false;
        this->EmitDiagnostic(target, decision.reason, false, decision);
      }
      else
      {
        if (state.dwellStart < 0)
          state.dwellStart = now;
        const double elapsed = now - state.dwellStart;
        if (elapsed >= this->pinchLimits.dwellSeconds)
        {
          if (!state.announced)
          {
            state.announced = true;
            if (this->harvestDynamics)
            {
              if (this->AttachHarvestedStem(target, decision, elapsed))
                this->EmitDiagnostic(target, "detached_and_attached", true, decision, elapsed);
              else
                this->EmitDiagnostic(target, "harvest_transition_failed", false,
                                     decision, elapsed);
            }
            else
              this->EmitDiagnostic(target, "continuous_pinch", true, decision, elapsed);
          }
        }
        else
          this->EmitDiagnostic(target, "dwell_in_progress", false, decision, elapsed);
      }
      ++it;
    }
    if (!sharedTarget && !leftOnly.empty() && !rightOnly.empty() &&
        leftOnly != rightOnly)
      this->EmitSimpleDiagnostic(leftOnly + "+" + rightOnly,
                                 "different_stems", false);
  }

  bool AttachHarvestedStem(const std::string &target,
                           const plant2sim::PinchDecision &decision,
                           double dwellElapsed)
  {
    if (this->harvestedStems.count(target))
      return false;
    auto plant = this->world->ModelByName(this->plantModelName);
    auto linkIt = this->plantLinks.find(target);
    auto jointIt = this->parentJointByStem.find(target);
    if (!plant || linkIt == this->plantLinks.end() ||
        jointIt == this->parentJointByStem.end() ||
        !jointIt->second->GetParent() || !jointIt->second->GetChild())
      return false;
    auto cut = jointIt->second;
    const auto parent = cut->GetParent();
    const auto child = cut->GetChild();
    cut->Detach();
    const std::string anchorName = "harvest_anchor_" + target;
    try
    {
      auto anchor = plant->CreateJoint(anchorName, "fixed", this->gripperFrame,
                                       linkIt->second);
      if (!anchor)
      {
        cut->Attach(parent, child);
        cut->Init();
        return false;
      }
      anchor->Init();
      this->harvestedStems.insert(target);
      this->harvestAnchors[target] = anchor;
      std::cout << "VX300S_HARVEST_COMPLETE target=" << target
                << " cut_joint=" << cut->GetName()
                << " anchor=gripper_to_" << target
                << " internal_joints_preserved=true" << std::endl;
      return true;
    }
    catch (const std::exception &error)
    {
      gzerr << "Harvest attach failed for " << target << ": " << error.what() << "\n";
      try
      {
        cut->Attach(parent, child);
        cut->Init();
      }
      catch (...)
      {
        gzerr << "Could not restore cut joint " << cut->GetName() << "\n";
      }
      return false;
    }
  }

  physics::WorldPtr world;
  physics::ModelPtr robotModel;
  transport::NodePtr node;
  event::ConnectionPtr connection;
  std::string modelName;
  std::vector<Pad> pads;
  std::mutex queueMutex;
  std::deque<std::pair<size_t, msgs::Contacts>> queue;
  std::string plantModelName;
  std::set<std::string> eligibleStemNames;
  std::map<std::string, physics::LinkPtr> plantCollisionToLink;
  std::map<std::string, physics::LinkPtr> plantLinks;
  std::map<std::string, physics::CollisionPtr> stemCollision;
  std::map<std::string, physics::JointPtr> parentJointByStem;
  std::map<std::string, physics::JointPtr> harvestAnchors;
  std::set<std::string> harvestedStems;
  physics::LinkPtr gripperFrame;
  std::array<physics::JointPtr, 2> fingerJoints;
  transport::PublisherPtr pinchPublisher;
  plant2sim::PinchLimits pinchLimits;
  std::map<std::string, TargetState> targets;
  std::map<std::string, std::pair<std::string, double>> lastDiagnostic;
  bool pinchEnabled = false;
  bool harvestDynamics = false;
  bool bound = false;
  double lastWaitLogTime = -1;
};
GZ_REGISTER_WORLD_PLUGIN(Vx300sPadContacts)
}
