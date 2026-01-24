#pragma once

#include "Parameter.h"
#include <QCheckBox>
#include <QColorDialog>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSlider>
#include <QSpinBox>
#include <QVBoxLayout>
#include <QWidget>

namespace kinetix {

/**
 * @brief Base class for parameter widgets.
 * Each parameter type has its own widget subclass.
 */
class ParameterWidget : public QWidget {
  Q_OBJECT
public:
  explicit ParameterWidget(Parameter *param, QWidget *parent = nullptr);
  virtual ~ParameterWidget() = default;

  Parameter *parameter() { return m_param; }

signals:
  void valueChanged();

protected:
  Parameter *m_param;
  QLabel *m_label;
};

/**
 * @brief Float parameter with slider and spinbox.
 */
class FloatParameterWidget : public ParameterWidget {
  Q_OBJECT
public:
  explicit FloatParameterWidget(Parameter *param, QWidget *parent = nullptr);

private slots:
  void onSliderChanged(int value);
  void onSpinBoxChanged(double value);

private:
  QSlider *m_slider;
  QDoubleSpinBox *m_spinBox;
  bool m_updating = false;
};

/**
 * @brief Int parameter with slider and spinbox.
 */
class IntParameterWidget : public ParameterWidget {
  Q_OBJECT
public:
  explicit IntParameterWidget(Parameter *param, QWidget *parent = nullptr);

private slots:
  void onSliderChanged(int value);
  void onSpinBoxChanged(int value);

private:
  QSlider *m_slider;
  QSpinBox *m_spinBox;
  bool m_updating = false;
};

/**
 * @brief Vector3 parameter with 3 spinboxes.
 */
class Vector3ParameterWidget : public ParameterWidget {
  Q_OBJECT
public:
  explicit Vector3ParameterWidget(Parameter *param, QWidget *parent = nullptr);

private slots:
  void onComponentChanged();

private:
  QDoubleSpinBox *m_x;
  QDoubleSpinBox *m_y;
  QDoubleSpinBox *m_z;
  bool m_updating = false;
};

/**
 * @brief Color parameter with color picker button.
 */
class ColorParameterWidget : public ParameterWidget {
  Q_OBJECT
public:
  explicit ColorParameterWidget(Parameter *param, QWidget *parent = nullptr);

private slots:
  void onButtonClicked();

private:
  QPushButton *m_button;
  void updateButtonColor();
};

/**
 * @brief Menu/dropdown parameter.
 */
class MenuParameterWidget : public ParameterWidget {
  Q_OBJECT
public:
  explicit MenuParameterWidget(Parameter *param, QWidget *parent = nullptr);

private slots:
  void onIndexChanged(int index);

private:
  QComboBox *m_comboBox;
};

/**
 * @brief Bool/checkbox parameter.
 */
class BoolParameterWidget : public ParameterWidget {
  Q_OBJECT
public:
  explicit BoolParameterWidget(Parameter *param, QWidget *parent = nullptr);

private slots:
  void onToggled(bool checked);

private:
  QCheckBox *m_checkBox;
};

/**
 * @brief String/text parameter.
 */
class StringParameterWidget : public ParameterWidget {
  Q_OBJECT
public:
  explicit StringParameterWidget(Parameter *param, QWidget *parent = nullptr);

private slots:
  void onTextChanged();

private:
  QLineEdit *m_lineEdit;
};

/**
 * @brief Factory function to create the appropriate widget for a parameter.
 */
ParameterWidget *createParameterWidget(Parameter *param,
                                       QWidget *parent = nullptr);

/**
 * @brief Panel that displays all parameters of a node.
 */
class NodeInspector : public QWidget {
  Q_OBJECT
public:
  explicit NodeInspector(QWidget *parent = nullptr);

  /// Set the parameter set to display
  void setParameters(ParameterSet *params);

  /// Clear all parameters
  void clear();

signals:
  void parameterChanged();

private:
  QVBoxLayout *m_layout;
  std::vector<ParameterWidget *> m_widgets;
};

} // namespace kinetix
