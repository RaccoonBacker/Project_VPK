#pragma once
#ifndef RDP_SIMPLIFIER_CONSTRAINED_H
#define RDP_SIMPLIFIER_CONSTRAINED_H

#include <vector>
#include "point.h"
#include "constraints.h"

namespace vpk {

class RDPSimplifierConstrained {
private:
    const ConstraintManager* constraintManager;
    
    double pointToLineDistance(const Point& p, const Point& a, const Point& b) const;
    
    std::vector<Point> simplifyWithConstraints(const std::vector<Point>& points, 
                                              double epsilon,
                                              const std::vector<bool>& fixedMask) const;
    
public:
    RDPSimplifierConstrained() : constraintManager(nullptr) {}
    
    void setConstraintManager(const ConstraintManager* manager) {
        constraintManager = manager;
    }
    
    // Основная функция упрощения с ограничениями
    std::vector<Point> simplify(const std::vector<Point>& points, 
                               double epsilon);
    
    // Адаптивное упрощение
    std::vector<Point> simplifyAdaptive(const std::vector<Point>& points,
                                       double minEpsilon = 0.01,
                                       double reductionFactor = 0.7);
    
    // Статистика по упрощению
    struct SimplificationStats {
        size_t originalPoints;
        size_t simplifiedPoints;
        double compressionRatio;
        double lengthChange;
        double epsilonUsed;
        size_t fixedPointsPreserved;
    };
    
    SimplificationStats getStats(const std::vector<Point>& original,
                                const std::vector<Point>& simplified,
                                double epsilon) const;
};

} // namespace vpk

#endif // RDP_SIMPLIFIER_CONSTRAINED_H