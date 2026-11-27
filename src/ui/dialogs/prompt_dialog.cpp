/******************************************************************************
 * @file   prompt_dialog.cpp
 * @brief  Simple OK/cancel prompt with an explanation; implementation
 *         file.
 *
 * @author Christian Brice
 ******************************************************************************/

// Related Header
#include "prompt_dialog.h"

// C++ Standard Library Headers
//   (none)

// Other Library Headers
#include <QDialogButtonBox>  // Qt::Widgets
#include <QLabel>            // Qt::Widgets
#include <QVBoxLayout>       // Qt::Widgets

// Project Headers
//   (none)

/* --- TABLE OF CONTENTS ---
 * !Class Management
 * !Getters & Setters
 */

//------------------------------------------------------------------------------
// !Class Management
//------------------------------------------------------------------------------

/**
 * @brief Standard constructor. The caller adds the form's rows (see
 *        `GetForm()`).
 *
 * @param parent Owning Qt widget
 * @param title Window title
 * @param hint What the inputs mean and how to choose them
 */
PromptDialog::PromptDialog(QWidget* parent, const QString& title,
                           const QString& hint)
    : QDialog(parent) {
    setWindowTitle(title);
    auto* layout = new QVBoxLayout(this);

    auto* l_hint = new QLabel(hint, this);
    l_hint->setWordWrap(true);
    layout->addWidget(l_hint);

    form_ = new QFormLayout();
    layout->addLayout(form_);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok
                                             | QDialogButtonBox::Cancel,
                                         this);
    connect(buttons, &QDialogButtonBox::accepted,  // OK
            this, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected,  // Cancel
            this, &QDialog::reject);
    layout->addWidget(buttons);
}

//------------------------------------------------------------------------------
// !Getters & Setters
//------------------------------------------------------------------------------

/**
 * @brief Gets the form that holds the dialog's input rows.
 */
QFormLayout* PromptDialog::GetForm() const {
    return form_;
}
