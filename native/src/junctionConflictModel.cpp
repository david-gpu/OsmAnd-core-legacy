#include "junctionConflictModel.h"

#include "binaryRead.h"
#include "commonOsmAndCore.h"
#include "routeSegment.h"
#include "routingContext.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <sstream>

namespace {

const double JC_STRAIGHT_ANGLE = M_PI / 6.0;
const double JC_UTURN_ANGLE = M_PI * 5.0 / 6.0;
const double JC_HALF_PI = M_PI / 2.0;
const double JC_HALF_PI_LIMIT = JC_HALF_PI - 1e-7;
const double JC_ANGLE_EPS = 1e-9;

std::string trimString(const std::string& value) {
	size_t start = 0;
	while (start < value.size() && std::isspace((unsigned char) value[start])) {
		start++;
	}
	size_t end = value.size();
	while (end > start && std::isspace((unsigned char) value[end - 1])) {
		end--;
	}
	return value.substr(start, end - start);
}

std::string lowerString(const std::string& value) {
	std::string res = value;
	std::transform(res.begin(), res.end(), res.begin(), [](unsigned char c) { return (char) std::tolower(c); });
	return res;
}

bool equalsIgnoreCase(const std::string& a, const std::string& b) {
	return lowerString(a) == lowerString(b);
}

bool startsWithIgnoreCase(const std::string& value, const std::string& prefix) {
	if (value.size() < prefix.size()) {
		return false;
	}
	return equalsIgnoreCase(value.substr(0, prefix.size()), prefix);
}

int parsePositiveInt(const std::string& value) {
	std::string trimmed = trimString(value);
	if (trimmed.empty()) {
		return -1;
	}
	size_t index = 0;
	while (index < trimmed.size() && std::isdigit((unsigned char) trimmed[index])) {
		index++;
	}
	if (index == 0) {
		return -1;
	}
	int parsed = atoi(trimmed.substr(0, index).c_str());
	return parsed > 0 ? parsed : -1;
}

double normalize360(double angle) {
	double result = angle;
	while (result < 0) {
		result += 2 * M_PI;
	}
	while (result >= 2 * M_PI) {
		result -= 2 * M_PI;
	}
	return result;
}

double bearingBetween(int x1, int y1, int x2, int y2) {
	double dx = (double) x2 - x1;
	double dy = (double) y1 - y2;
	if (dx == 0 && dy == 0) {
		return 0;
	}
	return atan2(dx, dy);
}

struct DirectionalLanes {
	int forward;
	int backward;
};

DirectionalLanes getDirectionalLanes(const SHARED_PTR<RouteDataObject>& road, int oneway) {
	int lanes = parsePositiveInt(road->getValue("lanes"));
	if (lanes <= 0 && road->getLanes() > 0) {
		lanes = road->getLanes();
	}
	int forward = parsePositiveInt(road->getValue("lanes:forward"));
	int backward = parsePositiveInt(road->getValue("lanes:backward"));
	int forwardLanes;
	int backwardLanes;
	if (oneway > 0) {
		forwardLanes = forward > 0 ? forward : (lanes > 0 ? lanes : 1);
		backwardLanes = 0;
	} else if (oneway < 0) {
		backwardLanes = backward > 0 ? backward : (lanes > 0 ? lanes : 1);
		forwardLanes = 0;
	} else if (forward > 0 || backward > 0) {
		if (forward > 0 && backward > 0) {
			forwardLanes = forward;
			backwardLanes = backward;
		} else if (forward > 0) {
			forwardLanes = forward;
			backwardLanes = (lanes > forward) ? lanes - forward : 1;
		} else {
			backwardLanes = backward;
			forwardLanes = (lanes > backward) ? lanes - backward : 1;
		}
	} else if (lanes > 0) {
		if (lanes <= 1) {
			forwardLanes = 1;
			backwardLanes = 1;
		} else {
			forwardLanes = (lanes + 1) / 2;
			backwardLanes = lanes / 2;
		}
	} else {
		forwardLanes = 1;
		backwardLanes = 1;
	}
	DirectionalLanes res;
	res.forward = forwardLanes;
	res.backward = backwardLanes;
	return res;
}

bool isMotorLeg(const SHARED_PTR<RouteDataObject>& road, const JunctionConflictConfiguration& configuration) {
	std::string highway;
	if (road && road->region) {
		highway = road->getHighway();
		if (highway.empty()) {
			highway = road->getValue("highway");
		}
	}
	if (configuration.isExemptHighway(highway)) {
		return false;
	}
	std::string motorVehicle = road && road->region ? road->getValue("motor_vehicle") : "";
	if (equalsIgnoreCase(trimString(motorVehicle), "no")) {
		return false;
	}
	std::string access = road && road->region ? road->getValue("access") : "";
	if (equalsIgnoreCase(trimString(access), "no")) {
		return false;
	}
	return true;
}

int getRoadOneway(const SHARED_PTR<RouteDataObject>& road) {
	if (!road || !road->region) {
		return 0;
	}
	int oneway = road->getOneway();
	return oneway > 0 ? 1 : (oneway < 0 ? -1 : 0);
}

std::string getTurnLanes(const SHARED_PTR<RouteDataObject>& road, int oneway, bool travelPositive) {
	std::string plain = road && road->region ? road->getValue("turn:lanes") : "";
	std::string forward = road && road->region ? road->getValue("turn:lanes:forward") : "";
	std::string backward = road && road->region ? road->getValue("turn:lanes:backward") : "";
	std::string result;
	if (oneway == 0) {
		result = travelPositive ? forward : backward;
		if (result.empty()) {
			result = plain;
		}
	} else {
		result = plain;
		if (result.empty()) {
			result = travelPositive ? forward : backward;
		}
	}
	return result;
}

bool hasApplicableTrafficSignal(const SHARED_PTR<RouteDataObject>& road, int point, bool travelPositiveWay) {
	if (!road || !road->region) {
		return false;
	}
	std::vector<uint32_t> pointTypes = road->getPointTypes(point);
	bool hasSignal = false;
	std::string signalDirection;
	std::string direction;
	for (uint32_t type : pointTypes) {
		if (road->region->routeEncodingRules.size() <= type) {
			continue;
		}
		RouteTypeRule& rule = road->region->quickGetEncodingRule(type);
		std::string tag = rule.getTag();
		std::string value = rule.getValue();
		if (startsWithIgnoreCase(value, "traffic_signals")) {
			hasSignal = true;
		}
		if (equalsIgnoreCase(tag, "traffic_signals:direction") && !value.empty()) {
			signalDirection = value;
		} else if (equalsIgnoreCase(tag, "direction") && !value.empty()) {
			direction = value;
		}
	}
	if (!hasSignal) {
		return false;
	}
	if (signalDirection.empty()) {
		signalDirection = road->getValue(point, "traffic_signals:direction");
	}
	if (direction.empty()) {
		direction = road->getValue(point, "direction");
	}
	std::string applicableDirection = !signalDirection.empty() ? signalDirection : direction;
	std::string trimmed = trimString(applicableDirection);
	if (trimmed.empty()) {
		return true;
	}
	if (equalsIgnoreCase(trimmed, "forward")) {
		return travelPositiveWay;
	}
	if (equalsIgnoreCase(trimmed, "backward")) {
		return !travelPositiveWay;
	}
	return true;
}

std::vector<std::string> splitString(const std::string& value, char delimiter, bool keepEmpty) {
	std::vector<std::string> result;
	size_t start = 0;
	while (true) {
		size_t pos = value.find(delimiter, start);
		if (pos == std::string::npos) {
			std::string part = value.substr(start);
			if (keepEmpty || !part.empty()) {
				result.push_back(part);
			}
			break;
		}
		result.push_back(value.substr(start, pos - start));
		start = pos + 1;
	}
	return result;
}

bool isStraightLane(const std::string& part) {
	return part == "none" || part.find("through") != std::string::npos ||
		   part.find("straight") != std::string::npos || part == "merge_to_left" || part == "merge_to_right";
}

bool isUTurnLane(const std::string& part) {
	return part.find("reverse") != std::string::npos || part.find("uturn") != std::string::npos ||
		   part.find("u_turn") != std::string::npos || part.find("u-turn") != std::string::npos;
}

bool isTurnLane(const std::string& part, const std::string& side) {
	if (isUTurnLane(part) || part.find("merge_to") != std::string::npos) {
		return false;
	}
	return part.find(side) != std::string::npos;
}

bool laneServes(const std::string& token, JunctionConflictMovementCost::MovementType movementType,
				bool leftSideNavigation) {
	std::vector<std::string> parts = splitString(token, ';', true);
	for (const std::string& raw : parts) {
		std::string part = lowerString(trimString(raw));
		if (part.empty()) {
			continue;
		}
		if (movementType == JunctionConflictMovementCost::STRAIGHT) {
			if (isStraightLane(part)) {
				return true;
			}
		} else if (movementType == JunctionConflictMovementCost::UTURN) {
			if (isUTurnLane(part)) {
				return true;
			}
		} else if (movementType == JunctionConflictMovementCost::INNER_TURN) {
			std::string side = leftSideNavigation ? "right" : "left";
			if (isTurnLane(part, side)) {
				return true;
			}
		} else if (movementType == JunctionConflictMovementCost::OUTER_TURN) {
			std::string side = leftSideNavigation ? "left" : "right";
			if (isTurnLane(part, side)) {
				return true;
			}
		}
	}
	return false;
}

int findClosestMatchingLane(const std::vector<std::string>& tokens,
							JunctionConflictMovementCost::MovementType movementType,
							bool leftSideNavigation) {
	int count = (int) tokens.size();
	for (int distance = 0; distance < count; distance++) {
		int index = leftSideNavigation ? distance : count - 1 - distance;
		if (laneServes(tokens[index], movementType, leftSideNavigation)) {
			return index;
		}
	}
	return -1;
}

int calculateApproachLaneChanges(const JunctionConflictLeg& incoming,
								 JunctionConflictMovementCost::MovementType movementType,
								 bool leftSideNavigation) {
	std::vector<std::string> tokens;
	if (!trimString(incoming.incomingTurnLanes).empty()) {
		tokens = splitString(incoming.incomingTurnLanes, '|', true);
	}
	int laneCount = !tokens.empty() ? (int) tokens.size() : incoming.incomingLanes;
	if (laneCount <= 1) {
		return 0;
	}
	int outermost = leftSideNavigation ? 0 : laneCount - 1;
	if (tokens.size() > 1) {
		int matching = findClosestMatchingLane(tokens, movementType, leftSideNavigation);
		if (matching >= 0) {
			return abs(matching - outermost);
		}
	}
	if (movementType == JunctionConflictMovementCost::INNER_TURN) {
		int innermost = leftSideNavigation ? laneCount - 1 : 0;
		return abs(innermost - outermost);
	}
	return 0;
}

JunctionConflictMovementCost::MovementType classifyMovement(double deflection, bool leftSideNavigation) {
	double absDeflection = abs(deflection);
	if (absDeflection <= JC_STRAIGHT_ANGLE + JC_ANGLE_EPS) {
		return JunctionConflictMovementCost::STRAIGHT;
	}
	if (absDeflection >= JC_UTURN_ANGLE - JC_ANGLE_EPS) {
		return JunctionConflictMovementCost::UTURN;
	}
	bool inner = leftSideNavigation ? deflection > 0 : deflection < 0;
	return inner ? JunctionConflictMovementCost::INNER_TURN : JunctionConflictMovementCost::OUTER_TURN;
}

const JunctionConflictLeg* findAheadLeg(const JunctionConflictNodeContext& node, double aheadDirection) {
	const JunctionConflictLeg* best = nullptr;
	double bestDistance = std::numeric_limits<double>::max();
	for (const JunctionConflictLeg& leg : node.legs) {
		double distance = abs(alignAngleDifference(leg.bearing - aheadDirection));
		if (distance < bestDistance - JC_ANGLE_EPS) {
			bestDistance = distance;
			best = &leg;
		}
	}
	return bestDistance < JC_HALF_PI_LIMIT ? best : nullptr;
}

const JunctionConflictLeg* findMergeLeg(const JunctionConflictNodeContext& node, double outgoingDirection,
										const JunctionConflictLeg& outgoing) {
	double oppositeOutgoing = alignAngleDifference(outgoingDirection + M_PI);
	const JunctionConflictLeg* best = nullptr;
	double bestDistance = std::numeric_limits<double>::max();
	for (const JunctionConflictLeg& leg : node.legs) {
		if (&leg == &outgoing) {
			continue;
		}
		double distance = abs(alignAngleDifference(leg.bearing - oppositeOutgoing));
		if (distance < bestDistance - JC_ANGLE_EPS) {
			bestDistance = distance;
			best = &leg;
		}
	}
	return bestDistance < JC_HALF_PI_LIMIT ? best : nullptr;
}

std::vector<const JunctionConflictLeg*> getInnerSectorLegs(const JunctionConflictNodeContext& node,
														   double aheadDirection, double deflection,
														   const JunctionConflictLeg* aheadLeg,
														   const JunctionConflictLeg& incoming,
														   const JunctionConflictLeg& outgoing) {
	std::vector<const JunctionConflictLeg*> result;
	for (const JunctionConflictLeg& leg : node.legs) {
		if (&leg == &incoming || &leg == &outgoing) {
			continue;
		}
		bool include = &leg == aheadLeg;
		if (!include) {
			double delta = alignAngleDifference(leg.bearing - aheadDirection);
			if (deflection > 0) {
				include = delta > JC_ANGLE_EPS && delta < deflection - JC_ANGLE_EPS;
			} else {
				include = delta < -JC_ANGLE_EPS && delta > deflection + JC_ANGLE_EPS;
			}
		}
		if (include) {
			result.push_back(&leg);
		}
	}
	return result;
}

bool containsLeg(const std::vector<const JunctionConflictLeg*>& legs, const JunctionConflictLeg* target) {
	for (const JunctionConflictLeg* leg : legs) {
		if (leg == target) {
			return true;
		}
	}
	return false;
}

} // namespace

JunctionConflictConfiguration::JunctionConflictConfiguration(double laneTimeSeconds, double laneChangeTimeSeconds,
															 const std::string& exemptHighways)
	: laneTimeSeconds(laneTimeSeconds), laneChangeTimeSeconds(laneChangeTimeSeconds) {
	if (this->laneTimeSeconds < 0 || !std::isfinite(this->laneTimeSeconds)) {
		this->laneTimeSeconds = 0;
	}
	if (this->laneChangeTimeSeconds < 0 || !std::isfinite(this->laneChangeTimeSeconds)) {
		this->laneChangeTimeSeconds = 0;
	}
	this->exemptHighways = parseExemptHighways(exemptHighways);
}

std::set<std::string> JunctionConflictConfiguration::parseExemptHighways(const std::string& value) {
	std::set<std::string> result;
	std::vector<std::string> parts = splitString(value, ',', true);
	for (const std::string& part : parts) {
		std::string trimmed = trimString(part);
		if (!trimmed.empty()) {
			result.insert(trimmed);
		}
	}
	return result;
}

bool JunctionConflictConfiguration::isExemptHighway(const std::string& highway) const {
	if (highway.empty()) {
		return false;
	}
	std::string lower = lowerString(trimString(highway));
	for (const std::string& exempt : exemptHighways) {
		if (lowerString(exempt) == lower) {
			return true;
		}
	}
	return false;
}

JunctionConflictLeg::JunctionConflictLeg(long long roadId, int nodePointIndex, int otherPointIndex, double bearing,
										 int incomingLanes, int outgoingLanes, bool motor,
										 const std::string& incomingTurnLanes, bool protectedApproach)
	: roadId(roadId), nodePointIndex(nodePointIndex), otherPointIndex(otherPointIndex),
	  bearing(alignAngleDifference(bearing)), incomingLanes(std::max(0, incomingLanes)),
	  outgoingLanes(std::max(0, outgoingLanes)), motor(motor), incomingTurnLanes(incomingTurnLanes),
	  protectedApproach(protectedApproach) {
}

JunctionConflictNodeContext::JunctionConflictNodeContext(const std::vector<JunctionConflictLeg>& legs,
														 bool leftSideNavigation)
	: legs(legs), leftSideNavigation(leftSideNavigation) {
	std::sort(this->legs.begin(), this->legs.end(),
			  [](const JunctionConflictLeg& a, const JunctionConflictLeg& b) {
				  return normalize360(a.bearing) < normalize360(b.bearing);
			  });
}

const JunctionConflictLeg* JunctionConflictNodeContext::findLeg(long long roadId, int nodePointIndex,
																int otherPointIndex) const {
	for (const JunctionConflictLeg& leg : legs) {
		if (leg.matches(roadId, nodePointIndex, otherPointIndex)) {
			return &leg;
		}
	}
	return nullptr;
}

JunctionConflictModel::JunctionConflictModel(const JunctionConflictConfiguration& configuration)
	: configuration(&configuration) {
}

void JunctionConflictModel::addLeg(std::vector<JunctionConflictLeg>& legs, const SHARED_PTR<RouteSegment>& out,
								   int nodeX, int nodeY) const {
	if (!out || !out->getRoad()) {
		return;
	}
	SHARED_PTR<RouteDataObject> road = out->getRoad();
	int nodePoint = out->getSegmentStart();
	int otherPoint = out->getSegmentEnd();
	for (const JunctionConflictLeg& leg : legs) {
		if (leg.matches(road->getId(), nodePoint, otherPoint)) {
			return;
		}
	}
	int otherX = road->getPoint31XTile(otherPoint);
	int otherY = road->getPoint31YTile(otherPoint);
	double bearing = bearingBetween(nodeX, nodeY, otherX, otherY);
	int oneway = getRoadOneway(road);
	DirectionalLanes lanes = getDirectionalLanes(road, oneway);
	bool rayPositive = out->isPositive();
	int outgoingLanes = rayPositive ? lanes.forward : lanes.backward;
	int incomingLanes = rayPositive ? lanes.backward : lanes.forward;
	bool motor = isMotorLeg(road, *configuration);
	bool incomingPositive = !rayPositive;
	std::string turnLanes = getTurnLanes(road, oneway, incomingPositive);
	bool protectedApproach = hasApplicableTrafficSignal(road, nodePoint, incomingPositive);
	legs.push_back(JunctionConflictLeg(road->getId(), nodePoint, otherPoint, bearing, incomingLanes,
									   outgoingLanes, motor, turnLanes, protectedApproach));
}

JunctionConflictNodeContext JunctionConflictModel::buildNodeContext(
	RoutingContext* ctx, const SHARED_PTR<RouteSegment>& currentSegment,
	const std::vector<SHARED_PTR<RouteSegment>>& connectedNextSegments,
	int nodeX, int nodeY, bool reverseWaySearch) const {
	std::vector<JunctionConflictLeg> legs;
	for (const SHARED_PTR<RouteSegment>& iter : connectedNextSegments) {
		if (!iter) {
			continue;
		}
		addLeg(legs, RouteSegment::initRouteSegment(iter, true), nodeX, nodeY);
		addLeg(legs, RouteSegment::initRouteSegment(iter, false), nodeX, nodeY);
	}
	return JunctionConflictNodeContext(legs, ctx->leftSideNavigation);
}

JunctionConflictMovementCost JunctionConflictModel::calculateMovementCost(
	const JunctionConflictNodeContext& node, const SHARED_PTR<RouteSegment>& incomingSegment,
	const SHARED_PTR<RouteSegment>& outgoingSegment, bool reverseWaySearch) const {
	if (!incomingSegment || !outgoingSegment) {
		return JunctionConflictMovementCost::zero(JunctionConflictMovementCost::STRAIGHT);
	}
	int incomingNodePoint = reverseWaySearch ? incomingSegment->getSegmentStart() : incomingSegment->getSegmentEnd();
	int incomingOtherPoint = reverseWaySearch ? incomingSegment->getSegmentEnd() : incomingSegment->getSegmentStart();
	int outgoingNodePoint = reverseWaySearch ? outgoingSegment->getSegmentEnd() : outgoingSegment->getSegmentStart();
	int outgoingOtherPoint = reverseWaySearch ? outgoingSegment->getSegmentStart() : outgoingSegment->getSegmentEnd();
	const JunctionConflictLeg* incoming = node.findLeg(incomingSegment->getRoad()->getId(), incomingNodePoint,
													   incomingOtherPoint);
	const JunctionConflictLeg* outgoing = node.findLeg(outgoingSegment->getRoad()->getId(), outgoingNodePoint,
													   outgoingOtherPoint);
	if (!incoming || !outgoing) {
		return JunctionConflictMovementCost::zero(JunctionConflictMovementCost::STRAIGHT);
	}
	return calculateMovementCost(node, *incoming, *outgoing);
}

JunctionConflictMovementCost JunctionConflictModel::calculateMovementCost(
	const JunctionConflictNodeContext& node, const JunctionConflictLeg& incoming,
	const JunctionConflictLeg& outgoing) const {
	double aheadDirection = alignAngleDifference(incoming.bearing + M_PI);
	double outgoingDirection = outgoing.bearing;
	double deflection = alignAngleDifference(outgoingDirection - aheadDirection);
	JunctionConflictMovementCost::MovementType movementType = classifyMovement(deflection, node.leftSideNavigation);
	const JunctionConflictLeg* aheadLeg = findAheadLeg(node, aheadDirection);
	const JunctionConflictLeg* mergeLeg = findMergeLeg(node, outgoingDirection, outgoing);
	bool protectedApproach = incoming.protectedApproach;
	int conflictLanes = 0;
	int approachChanges = 0;
	int outgoingChanges = 0;
	switch (movementType) {
		case JunctionConflictMovementCost::INNER_TURN:
			if (protectedApproach) {
				if (aheadLeg) {
					conflictLanes += aheadLeg->getConflictIncomingLanes();
				}
			} else {
				std::vector<const JunctionConflictLeg*> sector =
					getInnerSectorLegs(node, aheadDirection, deflection, aheadLeg, incoming, outgoing);
				for (const JunctionConflictLeg* leg : sector) {
					conflictLanes += leg->getConflictIncomingLanes();
				}
				if (mergeLeg && !containsLeg(sector, mergeLeg) && mergeLeg != &outgoing &&
					mergeLeg != &incoming && mergeLeg->getConflictIncomingLanes() > 0) {
					conflictLanes += 1;
				}
			}
			approachChanges = calculateApproachLaneChanges(incoming, movementType, node.leftSideNavigation);
			outgoingChanges = std::max(0, outgoing.outgoingLanes - 1);
			break;
		case JunctionConflictMovementCost::STRAIGHT:
			if (!protectedApproach) {
				for (const JunctionConflictLeg& leg : node.legs) {
					if (&leg == &incoming || &leg == &outgoing || &leg == aheadLeg) {
						continue;
					}
					conflictLanes += leg.getConflictIncomingLanes();
				}
			}
			approachChanges = calculateApproachLaneChanges(incoming, movementType, node.leftSideNavigation);
			break;
		case JunctionConflictMovementCost::OUTER_TURN:
			if (!protectedApproach && mergeLeg && mergeLeg != &incoming && mergeLeg != &outgoing &&
				mergeLeg->getConflictIncomingLanes() > 0) {
				conflictLanes += 1;
			}
			approachChanges = calculateApproachLaneChanges(incoming, movementType, node.leftSideNavigation);
			break;
		case JunctionConflictMovementCost::UTURN: {
			int oncomingIncomingRoad = incoming.motor ? incoming.outgoingLanes : 0;
			if (protectedApproach) {
				conflictLanes += oncomingIncomingRoad;
			} else {
				for (const JunctionConflictLeg& leg : node.legs) {
					if (&leg == &incoming) {
						continue;
					}
					conflictLanes += leg.getConflictIncomingLanes();
				}
				conflictLanes += oncomingIncomingRoad;
			}
			approachChanges = calculateApproachLaneChanges(incoming, movementType, node.leftSideNavigation);
			break;
		}
	}
	int laneChanges = approachChanges + outgoingChanges;
	double conflictSeconds = conflictLanes * configuration->laneTimeSeconds;
	double laneChangeSeconds = laneChanges * configuration->laneChangeTimeSeconds;
	return JunctionConflictMovementCost(movementType, conflictLanes, approachChanges, outgoingChanges,
										conflictSeconds, laneChangeSeconds,
										conflictSeconds + laneChangeSeconds);
}
