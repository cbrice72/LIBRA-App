/******************************************************************************
 * @file   prompt_dialog.h
 * @brief  Simple OK/cancel prompt with an explanation; header file.
 *
 * @author Christian Brice
 ******************************************************************************/

#pragma once

// C++ Standard Library Headers
//   (none)

// Other Library Headers
#include <QDialog>      // Qt::Widgets
#include <QFormLayout>  // Qt::Widgets

// Project Headers
//   (none)

/**
 * @brief Simple prompt for a few related values.
 */
class PromptDialog : public QDialog {
    // NOLINTBEGIN: required by Qt
    Q_OBJECT
    // NOLINTEND

  public:
    explicit PromptDialog(QWidget* parent, const QString& title,
                          const QString& hint);

    // --- Getters & Setters ---

    [[nodiscard]] QFormLayout* GetForm() const;

  private:
    // --- Data Members ---

    QFormLayout* form_{nullptr};
};
