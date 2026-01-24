#include "ParameterWidget.h"
#include <QFrame>

namespace kinetix {

// --- ParameterWidget Base ---

ParameterWidget::ParameterWidget(Parameter *param, QWidget *parent)
    : QWidget(parent), m_param(param) {
  auto *layout = new QHBoxLayout(this);
  layout->setContentsMargins(0, 2, 0, 2);

  m_label = new QLabel(QString::fromStdString(param->label()));
  m_label->setMinimumWidth(100);
  m_label->setToolTip(QString::fromStdString(param->tooltip()));
  layout->addWidget(m_label);
}

// --- FloatParameterWidget ---

FloatParameterWidget::FloatParameterWidget(Parameter *param, QWidget *parent)
    : ParameterWidget(param, parent) {
  auto *layout = qobject_cast<QHBoxLayout *>(this->layout());

  m_slider = new QSlider(Qt::Horizontal);
  m_slider->setRange(0, 1000);

  m_spinBox = new QDoubleSpinBox();
  m_spinBox->setDecimals(3);

  if (param->hasRange()) {
    m_spinBox->setRange(param->minValue(), param->maxValue());
  } else {
    m_spinBox->setRange(-1e6, 1e6);
  }

  // Set initial value
  float val = param->get<float>();
  m_spinBox->setValue(val);
  if (param->hasRange()) {
    int sliderVal = static_cast<int>(1000.0f * (val - param->minValue()) /
                                     (param->maxValue() - param->minValue()));
    m_slider->setValue(sliderVal);
  }

  layout->addWidget(m_slider, 1);
  layout->addWidget(m_spinBox);

  connect(m_slider, &QSlider::valueChanged, this,
          &FloatParameterWidget::onSliderChanged);
  connect(m_spinBox, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
          &FloatParameterWidget::onSpinBoxChanged);
}

void FloatParameterWidget::onSliderChanged(int value) {
  if (m_updating)
    return;
  m_updating = true;

  float t = value / 1000.0f;
  float val =
      m_param->minValue() + t * (m_param->maxValue() - m_param->minValue());
  m_spinBox->setValue(val);
  m_param->set(val);

  m_updating = false;
  emit valueChanged();
}

void FloatParameterWidget::onSpinBoxChanged(double value) {
  if (m_updating)
    return;
  m_updating = true;

  m_param->set(static_cast<float>(value));

  if (m_param->hasRange()) {
    float t = (value - m_param->minValue()) /
              (m_param->maxValue() - m_param->minValue());
    m_slider->setValue(static_cast<int>(t * 1000));
  }

  m_updating = false;
  emit valueChanged();
}

// --- IntParameterWidget ---

IntParameterWidget::IntParameterWidget(Parameter *param, QWidget *parent)
    : ParameterWidget(param, parent) {
  auto *layout = qobject_cast<QHBoxLayout *>(this->layout());

  m_slider = new QSlider(Qt::Horizontal);
  m_spinBox = new QSpinBox();

  if (param->hasRange()) {
    m_slider->setRange(static_cast<int>(param->minValue()),
                       static_cast<int>(param->maxValue()));
    m_spinBox->setRange(static_cast<int>(param->minValue()),
                        static_cast<int>(param->maxValue()));
  } else {
    m_slider->setRange(0, 100);
    m_spinBox->setRange(-1000000, 1000000);
  }

  int val = param->get<int>();
  m_slider->setValue(val);
  m_spinBox->setValue(val);

  layout->addWidget(m_slider, 1);
  layout->addWidget(m_spinBox);

  connect(m_slider, &QSlider::valueChanged, this,
          &IntParameterWidget::onSliderChanged);
  connect(m_spinBox, QOverload<int>::of(&QSpinBox::valueChanged), this,
          &IntParameterWidget::onSpinBoxChanged);
}

void IntParameterWidget::onSliderChanged(int value) {
  if (m_updating)
    return;
  m_updating = true;
  m_spinBox->setValue(value);
  m_param->set(value);
  m_updating = false;
  emit valueChanged();
}

void IntParameterWidget::onSpinBoxChanged(int value) {
  if (m_updating)
    return;
  m_updating = true;
  m_slider->setValue(value);
  m_param->set(value);
  m_updating = false;
  emit valueChanged();
}

// --- Vector3ParameterWidget ---

Vector3ParameterWidget::Vector3ParameterWidget(Parameter *param,
                                               QWidget *parent)
    : ParameterWidget(param, parent) {
  auto *layout = qobject_cast<QHBoxLayout *>(this->layout());

  m_x = new QDoubleSpinBox();
  m_y = new QDoubleSpinBox();
  m_z = new QDoubleSpinBox();

  for (auto *spin : {m_x, m_y, m_z}) {
    spin->setDecimals(3);
    spin->setRange(-1e6, 1e6);
    spin->setSingleStep(0.1);
  }

  glm::vec3 val = param->get<glm::vec3>();
  m_x->setValue(val.x);
  m_y->setValue(val.y);
  m_z->setValue(val.z);

  layout->addWidget(new QLabel("X"));
  layout->addWidget(m_x);
  layout->addWidget(new QLabel("Y"));
  layout->addWidget(m_y);
  layout->addWidget(new QLabel("Z"));
  layout->addWidget(m_z);

  connect(m_x, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
          &Vector3ParameterWidget::onComponentChanged);
  connect(m_y, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
          &Vector3ParameterWidget::onComponentChanged);
  connect(m_z, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
          &Vector3ParameterWidget::onComponentChanged);
}

void Vector3ParameterWidget::onComponentChanged() {
  if (m_updating)
    return;
  m_updating = true;

  glm::vec3 val(m_x->value(), m_y->value(), m_z->value());
  m_param->set(val);

  m_updating = false;
  emit valueChanged();
}

// --- ColorParameterWidget ---

ColorParameterWidget::ColorParameterWidget(Parameter *param, QWidget *parent)
    : ParameterWidget(param, parent) {
  auto *layout = qobject_cast<QHBoxLayout *>(this->layout());

  m_button = new QPushButton();
  m_button->setMinimumWidth(60);
  updateButtonColor();

  layout->addWidget(m_button, 1);

  connect(m_button, &QPushButton::clicked, this,
          &ColorParameterWidget::onButtonClicked);
}

void ColorParameterWidget::onButtonClicked() {
  glm::vec4 current = m_param->get<glm::vec4>();
  QColor initial = QColor::fromRgbF(current.r, current.g, current.b, current.a);

  QColor color = QColorDialog::getColor(initial, this, "Select Color",
                                        QColorDialog::ShowAlphaChannel);
  if (color.isValid()) {
    glm::vec4 newVal(color.redF(), color.greenF(), color.blueF(),
                     color.alphaF());
    m_param->set(newVal);
    updateButtonColor();
    emit valueChanged();
  }
}

void ColorParameterWidget::updateButtonColor() {
  glm::vec4 val = m_param->get<glm::vec4>();
  QColor color = QColor::fromRgbF(val.r, val.g, val.b, val.a);
  m_button->setStyleSheet(QString("background-color: %1").arg(color.name()));
}

// --- MenuParameterWidget ---

MenuParameterWidget::MenuParameterWidget(Parameter *param, QWidget *parent)
    : ParameterWidget(param, parent) {
  auto *layout = qobject_cast<QHBoxLayout *>(this->layout());

  m_comboBox = new QComboBox();
  for (const auto &item : param->menuItems()) {
    m_comboBox->addItem(QString::fromStdString(item));
  }
  m_comboBox->setCurrentIndex(param->get<int>());

  layout->addWidget(m_comboBox, 1);

  connect(m_comboBox, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
          &MenuParameterWidget::onIndexChanged);
}

void MenuParameterWidget::onIndexChanged(int index) {
  m_param->set(index);
  emit valueChanged();
}

// --- BoolParameterWidget ---

BoolParameterWidget::BoolParameterWidget(Parameter *param, QWidget *parent)
    : ParameterWidget(param, parent) {
  auto *layout = qobject_cast<QHBoxLayout *>(this->layout());

  m_checkBox = new QCheckBox();
  m_checkBox->setChecked(param->get<bool>());

  layout->addWidget(m_checkBox);
  layout->addStretch();

  connect(m_checkBox, &QCheckBox::toggled, this,
          &BoolParameterWidget::onToggled);
}

void BoolParameterWidget::onToggled(bool checked) {
  m_param->set(checked);
  emit valueChanged();
}

// --- StringParameterWidget ---

StringParameterWidget::StringParameterWidget(Parameter *param, QWidget *parent)
    : ParameterWidget(param, parent) {
  auto *layout = qobject_cast<QHBoxLayout *>(this->layout());

  m_lineEdit = new QLineEdit();
  m_lineEdit->setText(QString::fromStdString(param->get<std::string>()));

  layout->addWidget(m_lineEdit, 1);

  connect(m_lineEdit, &QLineEdit::editingFinished, this,
          &StringParameterWidget::onTextChanged);
}

void StringParameterWidget::onTextChanged() {
  m_param->set(m_lineEdit->text().toStdString());
  emit valueChanged();
}

// --- Factory Function ---

ParameterWidget *createParameterWidget(Parameter *param, QWidget *parent) {
  switch (param->type()) {
  case ParameterType::Float:
    return new FloatParameterWidget(param, parent);
  case ParameterType::Int:
    return new IntParameterWidget(param, parent);
  case ParameterType::Vector3:
    return new Vector3ParameterWidget(param, parent);
  case ParameterType::Color:
    return new ColorParameterWidget(param, parent);
  case ParameterType::Menu:
    return new MenuParameterWidget(param, parent);
  case ParameterType::Bool:
    return new BoolParameterWidget(param, parent);
  case ParameterType::String:
    return new StringParameterWidget(param, parent);
  default:
    return new ParameterWidget(param, parent);
  }
}

// --- NodeInspector ---

NodeInspector::NodeInspector(QWidget *parent) : QWidget(parent) {
  m_layout = new QVBoxLayout(this);
  m_layout->setAlignment(Qt::AlignTop);
  m_layout->setSpacing(4);
}

void NodeInspector::setParameters(ParameterSet *params) {
  clear();

  for (auto &param : params->all()) {
    auto *widget = createParameterWidget(&param, this);
    m_widgets.push_back(widget);
    m_layout->addWidget(widget);

    connect(widget, &ParameterWidget::valueChanged, this,
            &NodeInspector::parameterChanged);
  }

  m_layout->addStretch();
}

void NodeInspector::clear() {
  for (auto *w : m_widgets) {
    m_layout->removeWidget(w);
    delete w;
  }
  m_widgets.clear();
}

} // namespace kinetix
