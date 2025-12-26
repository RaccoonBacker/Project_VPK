#pragma once
#ifndef BSPLINE_SMOOTHER_CONSTRAINED_H
#define BSPLINE_SMOOTHER_CONSTRAINED_H

#include <vector>
#include "point.h"
#include "constraints.h"

namespace vpk {

class BSplineSmootherConstrained {
private:
    const ConstraintManager* constraintManager;
    
    // Создание интерполяционного B-сплайна с фиксированными точками
    std::vector<Point> createInterpolatingBSplineWithFixedPoints(
        const std::vector<Point>& points,
        const std::vector<Point>& fixedPoints,
        int num_points) const;
    
    // Создание сплайна Кэтмулла-Рома (проходит через все точки)
    std::vector<Point> createCatmullRomSpline(
        const std::vector<Point>& points,
        int num_points) const;
    
    // Стандартное сглаживание
    std::vector<Point> smoothStandard(
        const std::vector<Point>& points,
        double smoothing_factor,
        int num_points);
    
    // Создание интерполяционного B-сплайна
    std::vector<Point> createInterpolatingBSpline(
        const std::vector<Point>& points,
        const std::vector<Point>& fixedPoints) const;
        
    // Проверка, что все точки удовлетворяют ограничениям
    bool checkConstraints(const std::vector<Point>& points) const;
    
    // Коррекция точек для удовлетворения ограничениям
    void correctPoints(std::vector<Point>& points) const;
    
    // Вычисление контрольных точек с учетом фиксированных
    std::vector<Point> computeControlPoints(const std::vector<Point>& points,
                                          double smoothing_factor) const;
    
    std::vector<double> generateKnots(int n, int p) const;
    
    static double basisFunction(int i, int p, double u, const std::vector<double>& knots);
    
public:
    BSplineSmootherConstrained() : constraintManager(nullptr) {}
    
    void setConstraintManager(const ConstraintManager* manager) {
        constraintManager = manager;
    }
    
    // Сглаживание с учетом ограничений
    std::vector<Point> smooth(const std::vector<Point>& points,
                             double smoothing_factor = 0.3,
                             int num_points = 100);
    
    // Обработка всех файлов
    void processAllFiles(const std::string& input_folder = "visualize",
                        const std::string& output_folder = "visualize",
                        double smoothing_factor = 0.3);
};

} // namespace vpk

#endif // BSPLINE_SMOOTHER_CONSTRAINED_H