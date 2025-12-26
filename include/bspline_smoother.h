#pragma once

#ifndef BSPLINE_SMOOTHER_H
#define BSPLINE_SMOOTHER_H

#include <vector>
#include <string>
#include "trajectory_io.h"

namespace vpk {

class BSplineSmoother {
public:
    BSplineSmoother();
    
    /**
     * @brief Сглаживает траекторию с помощью кубического B-сплайна
     * @param points Исходные точки траектории
     * @param smoothing_factor Фактор сглаживания (0-1), где 0 - точное соответствие, 1 - максимальное сглаживание
     * @param num_points Количество точек в результирующей траектории
     * @return Сглаженная траектория
     */
    std::vector<Point> smooth(const std::vector<Point>& points, 
                              double smoothing_factor = 0.3, 
                              int num_points = 100);
    
    /**
     * @brief Обрабатывает все файлы с упрощенными траекториями
     * @param input_folder Папка с входными файлами
     * @param output_folder Папка для выходных файлов
     * @param smoothing_factor Фактор сглаживания
     */
    void processAllFiles(const std::string& input_folder = "visualize",
                         const std::string& output_folder = "visualize",
                         double smoothing_factor = 0.3);
    
    /**
     * @brief Вычисляет базисную функцию B-сплайна
     * @param i Индекс базисной функции
     * @param p Степень сплайна
     * @param u Параметр
     * @param knots Вектор узлов
     * @return Значение базисной функции
     */
    static double basisFunction(int i, int p, double u, const std::vector<double>& knots);
    
private:
    /**
     * @brief Вычисляет вектор узлов для B-сплайна
     * @param n Количество контрольных точек
     * @param p Степень сплайна
     * @return Вектор узлов
     */
    std::vector<double> generateKnots(int n, int p);
    
    /**
     * @brief Находит параметрическое значение u для точки
     * @param points Вектор точек
     * @param index Индекс точки
     * @return Параметрическое значение
     */
    double chordLengthParameterization(const std::vector<Point>& points, int index);
    
    /**
     * @brief Вычисляет контрольные точки для B-сплайна
     * @param points Исходные точки
     * @param smoothing_factor Фактор сглаживания
     * @return Вектор контрольных точек
     */
    std::vector<Point> computeControlPoints(const std::vector<Point>& points, 
                                           double smoothing_factor);
};

} // namespace vpk

#endif // BSPLINE_SMOOTHER_H