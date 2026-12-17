#ifndef _OSMAND_JUNCTION_CONFLICT_MODEL_H
#define _OSMAND_JUNCTION_CONFLICT_MODEL_H

#include "CommonCollections.h"

#include <set>
#include <string>
#include <vector>

struct RouteDataObject;
struct RouteSegment;
struct RoutingContext;

struct JunctionConflictConfiguration {
	double laneTimeSeconds;
	double laneChangeTimeSeconds;
	std::set<std::string> exemptHighways;

	JunctionConflictConfiguration() : laneTimeSeconds(0), laneChangeTimeSeconds(0) {
	}

	JunctionConflictConfiguration(double laneTimeSeconds, double laneChangeTimeSeconds,
								  const std::string& exemptHighways);

	bool isEnabled() const {
		return laneTimeSeconds > 0 || laneChangeTimeSeconds > 0;
	}

	bool isExemptHighway(const std::string& highway) const;

	static std::set<std::string> parseExemptHighways(const std::string& value);
};

struct JunctionConflictLeg {
	long long roadId;
	int nodePointIndex;
	int otherPointIndex;
	double bearing;
	int incomingLanes;
	int outgoingLanes;
	bool motor;
	std::string incomingTurnLanes;
	bool protectedApproach;

	JunctionConflictLeg(long long roadId, int nodePointIndex, int otherPointIndex, double bearing,
						int incomingLanes, int outgoingLanes, bool motor,
						const std::string& incomingTurnLanes, bool protectedApproach);

	int getConflictIncomingLanes() const {
		return motor ? incomingLanes : 0;
	}

	bool matches(long long roadId, int nodePointIndex, int otherPointIndex) const {
		return this->roadId == roadId && this->nodePointIndex == nodePointIndex &&
			   this->otherPointIndex == otherPointIndex;
	}
};

struct JunctionConflictNodeContext {
	std::vector<JunctionConflictLeg> legs;
	bool leftSideNavigation;

	JunctionConflictNodeContext(const std::vector<JunctionConflictLeg>& legs, bool leftSideNavigation);

	bool isConflictNode() const {
		return legs.size() > 2;
	}

	const JunctionConflictLeg* findLeg(long long roadId, int nodePointIndex, int otherPointIndex) const;
};

struct JunctionConflictMovementCost {
	enum MovementType {
		STRAIGHT,
		INNER_TURN,
		OUTER_TURN,
		UTURN
	};

	MovementType movementType;
	int conflictLanes;
	int approachLaneChanges;
	int outgoingLaneChanges;
	double conflictSeconds;
	double laneChangeSeconds;
	double totalSeconds;

	JunctionConflictMovementCost(MovementType movementType, int conflictLanes, int approachLaneChanges,
								 int outgoingLaneChanges, double conflictSeconds, double laneChangeSeconds,
								 double totalSeconds)
		: movementType(movementType), conflictLanes(conflictLanes), approachLaneChanges(approachLaneChanges),
		  outgoingLaneChanges(outgoingLaneChanges), conflictSeconds(conflictSeconds),
		  laneChangeSeconds(laneChangeSeconds), totalSeconds(totalSeconds) {
	}

	int getLaneChanges() const {
		return approachLaneChanges + outgoingLaneChanges;
	}

	static JunctionConflictMovementCost zero(MovementType movementType) {
		return JunctionConflictMovementCost(movementType, 0, 0, 0, 0, 0, 0);
	}
};

class JunctionConflictModel {
   private:
	const JunctionConflictConfiguration* configuration;

	void addLeg(std::vector<JunctionConflictLeg>& legs, const SHARED_PTR<RouteSegment>& out,
				int nodeX, int nodeY) const;
	JunctionConflictMovementCost calculateMovementCost(const JunctionConflictNodeContext& node,
													   const JunctionConflictLeg& incoming,
													   const JunctionConflictLeg& outgoing) const;

   public:
	explicit JunctionConflictModel(const JunctionConflictConfiguration& configuration);

	bool isEnabled() const {
		return configuration->isEnabled();
	}

	JunctionConflictNodeContext buildNodeContext(RoutingContext* ctx, const SHARED_PTR<RouteSegment>& currentSegment,
												 const std::vector<SHARED_PTR<RouteSegment>>& connectedNextSegments,
												 int nodeX, int nodeY, bool reverseWaySearch) const;

	JunctionConflictMovementCost calculateMovementCost(const JunctionConflictNodeContext& node,
													   const SHARED_PTR<RouteSegment>& incomingSegment,
													   const SHARED_PTR<RouteSegment>& outgoingSegment,
													   bool reverseWaySearch) const;
};

#endif /* _OSMAND_JUNCTION_CONFLICT_MODEL_H */
