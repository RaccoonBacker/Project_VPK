#pragma once
#include <vector>
#include <string>
#include "point.h"

namespace vpk {

class TrajectoryIO {
public:
    // Загрузка траектории из файла
    static std::vector<Point> loadFromFile(const std::string& filename);
    
    // Сохранение траектории в файл
    static bool saveToFile(const std::vector<Point>& points, 
                          const std::string& filename);
    
    // Генерация тестовой траектории
    static std::vector<Point> generateTestTrajectory(size_t numPoints = 20);
    
    // Вывод траектории на экран
    static void printTrajectory(const std::vector<Point>& points, 
                               const std::string& title = "",
                               size_t maxPointsToShow = 10);
    
    // Расчет длины траектории
    static double calculateLength(const std::vector<Point>& points);
    
    // Сравнение двух траекторий
    static void compareTrajectories(const std::vector<Point>& original,
                                   const std::vector<Point>& simplified,
                                   const std::string& testName = "");
};

} // namespace vpk