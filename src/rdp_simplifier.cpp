#include "rdp_simplifier.h"
#include <algorithm>
#include <cmath>
#include <stack>

namespace vpk {

double RDPSimplifier::pointToLineDistance(const Point& p, const Point& a, const Point& b) {
    // Вычисляем расстояние от точки p до отрезка ab
    double A = p.x - a.x;
    double B = p.y - a.y;
    double C = b.x - a.x;
    double D = b.y - a.y;
    
    double dot = A * C + B * D;
    double len_sq = C * C + D * D;
    double param = (len_sq != 0) ? dot / len_sq : -1;
    
    double xx, yy;
    
    if (param < 0) {
        xx = a.x;
        yy = a.y;
    } else if (param > 1) {
        xx = b.x;
        yy = b.y;
    } else {
        xx = a.x + param * C;
        yy = a.y + param * D;
    }
    
    double dx = p.x - xx;
    double dy = p.y - yy;
    return std::sqrt(dx * dx + dy * dy);
}

std::vector<Point> RDPSimplifier::simplify(const std::vector<Point>& points, double epsilon) {
    if (points.size() <= 2) return points;
    
    // Находим точку с максимальным расстоянием
    size_t index = 0;
    double maxDistance = 0;
    
    Point first = points.front();
    Point last = points.back();
    
    for (size_t i = 1; i < points.size() - 1; ++i) {
        double distance = pointToLineDistance(points[i], first, last);
        if (distance > maxDistance) {
            maxDistance = distance;
            index = i;
        }
    }
    
    // Если максимальное расстояние больше epsilon, рекурсивно упрощаем
    if (maxDistance > epsilon) {
        std::vector<Point> leftSegment(points.begin(), points.begin() + index + 1);
        std::vector<Point> rightSegment(points.begin() + index, points.end());
        
        std::vector<Point> leftResult = simplify(leftSegment, epsilon);
        std::vector<Point> rightResult = simplify(rightSegment, epsilon);
        
        // Объединяем результаты (убираем дубликат средней точки)
        std::vector<Point> result;
        result.reserve(leftResult.size() + rightResult.size() - 1);
        
        result.insert(result.end(), leftResult.begin(), leftResult.end() - 1);
        result.insert(result.end(), rightResult.begin(), rightResult.end());
        
        return result;
    } else {
        // Возвращаем только первую и последнюю точки
        return std::vector<Point>{first, last};
    }
}

std::vector<Point> RDPSimplifier::simplifyAdaptive(const std::vector<Point>& points,
                                                   double minEpsilon,
                                                   double reductionFactor) {
    if (points.size() <= 2) return points;
    
    std::vector<Point> result = points;
    double epsilon = 1.0; // Начинаем с большого epsilon
    
    while (epsilon >= minEpsilon && result.size() > 2) {
        std::vector<Point> simplified = simplify(result, epsilon);
        
        // Если упрощение слишком агрессивное, останавливаемся
        if (simplified.size() <= 2) break;
        
        result = simplified;
        epsilon *= reductionFactor;
    }
    
    return result;
}

RDPSimplifier::SimplificationStats RDPSimplifier::getStats(const std::vector<Point>& original,
                                                           const std::vector<Point>& simplified,
                                                           double epsilon) const {
    SimplificationStats stats;
    stats.originalPoints = original.size();
    stats.simplifiedPoints = simplified.size();
    stats.epsilonUsed = epsilon;
    
    if (original.size() > 0) {
        stats.compressionRatio = 100.0 * (original.size() - simplified.size()) / original.size();
        
        // Вычисляем длины
        double originalLength = 0.0;
        double simplifiedLength = 0.0;
        
        for (size_t i = 1; i < original.size(); ++i) {
            originalLength += original[i].distance(original[i-1]);
        }
        
        for (size_t i = 1; i < simplified.size(); ++i) {
            simplifiedLength += simplified[i].distance(simplified[i-1]);
        }
        
        if (originalLength > 0) {
            stats.lengthChange = 100.0 * (simplifiedLength - originalLength) / originalLength;
        } else {
            stats.lengthChange = 0.0;
        }
    } else {
        stats.compressionRatio = 0.0;
        stats.lengthChange = 0.0;
    }
    
    return stats;
}

} // namespace vpk