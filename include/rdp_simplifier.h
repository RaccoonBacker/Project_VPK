#pragma once
#include <vector>
#include "point.h"

namespace vpk {

class RDPSimplifier {
private:
    static double pointToLineDistance(const Point& p, const Point& a, const Point& b);
    
public:
    // Основная функция упрощения
    std::vector<Point> simplify(const std::vector<Point>& points, double epsilon);
    
    // Адаптивное упрощение
    std::vector<Point> simplifyAdaptive(const std::vector<Point>& points, 
                                       double minEpsilon = 0.01,
                                       double reductionFactor = 0.7);
    
    // Статистика по упрощению
    struct SimplificationStats {
        size_t originalPoints;
        size_t simplifiedPoints;
        double compressionRatio; // в процентах
        double lengthChange;     // в процентах
        double epsilonUsed;
    };
    
    SimplificationStats getStats(const std::vector<Point>& original,
                                const std::vector<Point>& simplified,
                                double epsilon) const;
};

} // namespace vpk