#pragma once
#ifndef CONSTRAINTS_H
#define CONSTRAINTS_H

#include <vector>
#include <string>
#include "point.h"

namespace vpk {

// Тип ограничения
enum class ConstraintType {
    FIXED_POINT,      // Фиксированная точка (нельзя двигать)
    INEQUALITY_X_GT,  // X > value
    INEQUALITY_X_LT,  // X < value
    INEQUALITY_Y_GT,  // Y > value
    INEQUALITY_Y_LT,  // Y < value
    REGION_AVOIDANCE  // Область для избегания
};

// Структура ограничения
struct Constraint {
    ConstraintType type;
    double value1;  // Для неравенств: значение
    double value2;  // Для областей: второе значение
    Point point;    // Для фиксированных точек
    
    Constraint(ConstraintType t, double v1 = 0.0, double v2 = 0.0)
        : type(t), value1(v1), value2(v2) {}
    
    Constraint(ConstraintType t, const Point& p)
        : type(t), point(p) {}
};

// Структура параметров ограничений
struct ConstraintParams {
    bool useFixedPoints;
    bool useInequalities;
    double stepSize; // Шаг отступа: 1 (целые), 0.1 (десятичные), 0.01 (сотые)
    
    ConstraintParams() 
        : useFixedPoints(false), useInequalities(false), stepSize(0.01) {}
};

// Класс для работы с ограничениями
class ConstraintManager {
private:
    std::vector<Constraint> constraints;
    ConstraintParams params;
    
public:
    ConstraintManager() {}
    
    // Загрузка ограничений из файла
    bool loadFromFile(const std::string& filename);
    
    // Сохранение ограничений в файл
    bool saveToFile(const std::string& filename) const;
    
    // Добавление ограничения
    void addConstraint(const Constraint& constraint);
    
    // Применение ограничений к траектории
    void applyConstraints(std::vector<Point>& trajectory) const;
    
    // Проверка, является ли точка фиксированной
    bool isFixedPoint(const Point& p, double tolerance = 0.001) const;
    
    // Проверка, удовлетворяет ли точка всем неравенствам
    bool satisfiesInequalities(const Point& p) const;
    
    // Коррекция точки для удовлетворения неравенствам
    Point correctPoint(const Point& p) const;
    
    // Добавление фиксированной точки в траекторию
    void insertFixedPoints(std::vector<Point>& trajectory) const;
    
    // Получение параметров
    const ConstraintParams& getParams() const { return params; }
    
    // Установка параметров
    void setParams(const ConstraintParams& p) { params = p; }
    
    // Получение фиксированных точек
    std::vector<Point> getFixedPoints() const;
    
    // Очистка всех ограничений
    void clear() { constraints.clear(); }
};

} // namespace vpk

#endif // CONSTRAINTS_H