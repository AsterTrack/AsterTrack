/**
AsterTrack Optical Tracking System
Copyright (C)  2026 Seneral <seneral@seneral.dev> and contributors

MIT License

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/


#ifndef IMGUI_CUSTOM_H
#define IMGUI_CUSTOM_H

#include "imgui.h"
#include "imgui/imgui_internal.h"

#include "imgui_layout.hpp"

#include <string>


ImU32 tintColor(ImU32 base, ImU32 tint);

bool CheckButton(const char* str_id);
bool CrossButton(const char* str_id);
bool PlusButton(const char* str_id);
bool MinusButton(const char* str_id);
bool RetryButton(const char* str_id);
bool CircleButton(const char* str_id, bool filled = true);

bool CircularButton(const char* str_id, float size, ImVec4 color = ImVec4(1,1,1,1), ImGuiButtonFlags flags = ImGuiButtonFlags_None);

bool CheckboxInput(const char *label, bool *value);

bool BooleanProperty(const char *label, bool *value, const bool *compare = nullptr);

bool TextProperty(const char *label, std::string *value, const std::string *compare = nullptr);

template<typename Scalar>
bool ScalarFieldsN(const char *label, const char *unit, int N, Scalar *value, const Scalar *compare, Scalar min, Scalar max, Scalar editFactor = 1, const char *fmt = nullptr);

template<typename Scalar>
bool ScalarInputN(const char *label, const char *unit, Scalar *value, Scalar *value2, const Scalar *compare, Scalar min, Scalar max, Scalar step = 1, Scalar editFactor = 1, const char *fmt = nullptr);

template<typename Scalar>
bool ScalarInput2(const char *label, const char *unit, Scalar *value, Scalar *value2, Scalar min, Scalar max, Scalar step = 1, Scalar editFactor = 1, const char *fmt = nullptr)
{ return ScalarInputN(label, unit, value, value2, (const Scalar*)nullptr, min, max, step, editFactor, fmt); }

template<typename Scalar>
bool ScalarInput(const char *label, const char *unit, Scalar *value, Scalar min, Scalar max, Scalar step = 1, Scalar editFactor = 1, const char *fmt = nullptr)
{ return ScalarInputN(label, unit, value, (Scalar*)nullptr, (const Scalar*)nullptr, min, max, step, editFactor, fmt); }

template<typename Scalar>
bool ScalarProperty(const char *label, const char *unit, Scalar *value, const Scalar *compare, Scalar min, Scalar max, Scalar step = 1, Scalar editFactor = 1, const char *fmt = nullptr)
{ return ScalarInputN(label, unit, value, (Scalar*)nullptr, compare, min, max, step, editFactor, fmt); }

template<typename Scalar>
bool SliderInputN(const char *label, Scalar *value, Scalar *value2, Scalar min, Scalar max, Scalar editFactor = 1, const char *fmt = nullptr);

template<typename Scalar>
inline bool SliderInput(const char *label, Scalar *value, Scalar min, Scalar max, Scalar editFactor = 1, const char *fmt = nullptr)
{
	return SliderInputN<Scalar>(label, value, (Scalar*)nullptr, min, max, editFactor, fmt);
}

bool BeginIconDropdown(const char *str_id, ImTextureID iconTex, ImVec2 iconSize, ImGuiComboFlags flags);
bool BeginIconDropdown(const char *icon, const char *str_id, ImGuiComboFlags flags);

bool BeginLabelledCombo(const char* label, const char* preview_value, ImGuiComboFlags flags = 0);
void EndLabelledCombo();

bool ComboProperty(const char *label, int *current_item, const int *compare_item, const char *items_separated_by_zeros);

bool BeginInteractiveItemTooltip(const char* str_id = "");
void EndInteractiveItemTooltip();

bool BeginPopup(const ImGuiID id, ImGuiWindowFlags flags = 0);

/**
 * Adds an interactable background item that other items can overlap with
 * Returns whether the interaction surface itself is pressed
 * Also outputs hovered and hold states
 */
static inline bool InteractionSurface(const char *idLabel, ImRect rect, bool &hovered, bool &held, ImGuiButtonFlags flags = ImGuiButtonFlags_PressedOnClick)
{
	ImGui::SetNextItemAllowOverlap();
	ImGuiID id = ImGui::GetID(idLabel);
	ImGui::ItemAdd(rect, id);
	return ImGui::ButtonBehavior(rect, id, &hovered, &held, flags);
}

static bool SaveButton(const char* label, const ImVec2 &size, bool marked)
{
	if (marked)
	{
		ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.45f, 0.25f, 0.25f, 1.00f));
		ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.50f, 0.38f, 0.38f, 1.00f));
	}
	bool press = ImGui::Button(label, size);
	if (marked)
	{
		ImGui::PopStyleColor(2);
	}
	return press;
}

static inline void BeginSection(const char *label)
{
	/* ImGui::BeginGroup();
	ImGui::Text(label);
	ImGui::Separator();
	ImGui::EndGroup(); */

	ImGui::PushStyleVar(ImGuiStyleVar_SeparatorTextBorderSize, 6.0f);
	ImGui::SeparatorText(label);
	ImGui::PopStyleVar();
	ImGui::PushID(label);

}

static inline void EndSection()
{
	ImGui::Dummy(ImVec2(0, 4));
	ImGui::PopID();
}

static inline bool TreeNodeIDWrapper(const char* label, ImGuiTreeNodeFlags flags)
{ // Like CollapsingHeader but with ID and hiding contents if disabled
	ImGuiWindow* window = ImGui::GetCurrentWindow();
	if (window->SkipItems)
		return false;
	ImGuiID id = window->GetID(label);
	if (!ImGui::TreeNodeBehavior(id, flags, label))
		return false;
	if ((ImGui::GetCurrentContext()->CurrentItemFlags & ImGuiItemFlags_Disabled) != 0)
		return false;
	ImGui::PushID(id);
	return true;
}

static inline bool BeginCollapsingRegion(const char* label, ImGuiTreeNodeFlags flags = 0)
{ // Like CollapsingHeader but with ID and hiding contents if disabled
	return TreeNodeIDWrapper(label, flags | ImGuiTreeNodeFlags_Framed | ImGuiTreeNodeFlags_AllowOverlap | ImGuiTreeNodeFlags_NoTreePushOnOpen);
}
static inline void EndCollapsingRegion()
{
	ImGui::PopID();
}

static inline bool BeginCollapsingSection(const char* label, ImGuiTreeNodeFlags flags = 0)
{ // Like CollapsingRegion but withoud frame
	ImGui::AlignTextToFramePadding();
	return TreeNodeIDWrapper(label, flags | ImGuiTreeNodeFlags_SpanFullWidth | ImGuiTreeNodeFlags_AllowOverlap | ImGuiTreeNodeFlags_NoTreePushOnOpen);
}
static inline void EndCollapsingSection()
{
	ImGui::PopID();
}

static inline bool BeginCollapsingSubsection(const char* label, ImGuiTreeNodeFlags flags = 0)
{ // Like CollapsingSection but with indentation (relying on TreeNode for both ID and indent)
	ImGui::AlignTextToFramePadding();
	return ImGui::TreeNodeEx(label, flags | ImGuiTreeNodeFlags_SpanFullWidth | ImGuiTreeNodeFlags_AllowOverlap);
}
static inline void EndCollapsingSubsection()
{
	ImGui::TreePop();
}

static void BeginLabelledGroup(const char* fmt, ...)
{
	ImGui::BeginGroup();

	ImGui::AlignTextToFramePadding();
	va_list args;
	va_start(args, fmt);
	ImGui::TextV(fmt, args);
	va_end(args);

	SameLineTrailing(SizeWidthDiv3_2().x);
	ImGui::SetNextItemWidth(SizeWidthDiv3_2().x);
}

static inline void BeginViewToolbar()
{
	ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 4.0f);
	ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(3,3));
	ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImGui::GetStyle().WindowPadding);
	ImGui::PushStyleVar(ImGuiStyleVar_Alpha, 0.8f);
	ImGui::AlignTextToFramePadding();
}

static inline void EndViewToolbar()
{
	ImGui::PopStyleVar(4);
}

static inline bool IconButton(const char *iconLabel, const char *strID = nullptr)
{
	if (strID) ImGui::PushID(strID);
	ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(ImGui::GetStyle().FramePadding.y, ImGui::GetStyle().FramePadding.y));
	bool pressed = ImGui::Button(iconLabel, SizeFrame());
	ImGui::PopStyleVar();
	if (strID) ImGui::PopID();
	return pressed;
}

static inline bool InlineIconButton(const char *iconLabel, const char *strID = nullptr)
{
	if (strID) ImGui::PushID(strID);
	auto &style = ImGui::GetStyle();
	ImVec2 touchPadding = style.TouchExtraPadding;
	style.TouchExtraPadding = ImVec2(touchPadding.x + style.FramePadding.x, touchPadding.y + style.FramePadding.y);
	ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(0, 0));
	ImGui::PushStyleColor(ImGuiCol_Button, ImGuiCol_FrameBg);
	bool pressed = ImGui::Button(iconLabel, SizeFrame());
	style.TouchExtraPadding = touchPadding;
	ImGui::PopStyleColor();
	ImGui::PopStyleVar();
	if (strID) ImGui::PopID();
	return pressed;
}

#endif // IMGUI_CUSTOM_H