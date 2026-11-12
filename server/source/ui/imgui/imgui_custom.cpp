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

#ifndef IMGUI_DEFINE_MATH_OPERATORS
#define IMGUI_DEFINE_MATH_OPERATORS
#endif

#include "imgui_custom.hpp"
#include "imgui/misc/cpp/imgui_stdlib.h"

#include <type_traits>
#include <string>
#include <cstdio>
#include <cstdint>
#include <cmath>
#include <algorithm>
#include <vector>

ImU32 tintColor(ImU32 base, ImU32 tint)
{
	ImVec4 col1 = ImGui::ColorConvertU32ToFloat4(base);
	ImVec4 col2 = ImGui::ColorConvertU32ToFloat4(tint);
	col1 = col1 * col2;
	return ImGui::ColorConvertFloat4ToU32(col1);
}
ImU32 tintColor(ImVec4 base, ImVec4 tint)
{
	base = base * tint;
	return ImGui::ColorConvertFloat4ToU32(base);
}
ImU32 tintStyle(ImGuiCol base, ImVec4 tint)
{
	return ImGui::ColorConvertFloat4ToU32(ImGui::GetStyleColorVec4(base) * tint);
}

bool IconButtonEx(const char* str_id, ImVec2 size, ImGuiButtonFlags flags, ImRect &bb)
{
	ImGuiContext& g = *GImGui;
	ImGuiWindow* window = ImGui::GetCurrentWindow();
	if (window->SkipItems)
		return false;

	const ImGuiID id = window->GetID(str_id);
	bb = ImRect(window->DC.CursorPos, window->DC.CursorPos + size);
	const float default_size = ImGui::GetFrameHeight();
	ImGui::ItemSize(size, (size.y >= default_size) ? g.Style.FramePadding.y : -1.0f);
	if (!ImGui::ItemAdd(bb, id))
		return false;

	bool hovered, held;
	bool pressed = ImGui::ButtonBehavior(bb, id, &hovered, &held, flags);

	// Render
	const ImU32 bg_col = ImGui::GetColorU32((held && hovered) ? ImGuiCol_ButtonActive : hovered ? ImGuiCol_ButtonHovered : ImGuiCol_Button);
	ImGui::RenderNavCursor(bb, id);
	ImGui::RenderFrame(bb.Min, bb.Max, bg_col, true, g.Style.FrameRounding);

	IMGUI_TEST_ENGINE_ITEM_INFO(id, str_id, g.LastItemData.StatusFlags);
	return pressed;
}

bool CheckButton(const char* str_id)
{
	float sz = ImGui::GetFrameHeight();
	ImRect bb;
	bool pressed = IconButtonEx(str_id, ImVec2(sz, sz), ImGuiButtonFlags_None, bb);

	const ImU32 text_col = ImGui::GetColorU32(ImGuiCol_Text);
	float cmSize = ImGui::GetFontSize()*0.8f;
	ImVec2 margin = ImVec2(ImMax(0.0f, (bb.GetSize().x - cmSize) * 0.5f), ImMax(0.0f, (bb.GetSize().y - cmSize) * 0.5f));
	ImGui::RenderCheckMark(ImGui::GetWindowDrawList(), bb.Min + margin, text_col, cmSize);

	return pressed;
}

bool CrossButton(const char* str_id)
{
	float sz = ImGui::GetFrameHeight();
	ImRect bb;
	bool pressed = IconButtonEx(str_id, ImVec2(sz, sz), ImGuiButtonFlags_None, bb);

	const ImU32 text_col = ImGui::GetColorU32(ImGuiCol_Text);
	float cExt = ImGui::GetFontSize() * 0.5f * 0.7071f - 1.0f;
	ImVec2 center = bb.GetCenter();
	ImGui::GetWindowDrawList()->AddLine(center + ImVec2(+cExt, +cExt), center + ImVec2(-cExt, -cExt), text_col, 2.0f);
	ImGui::GetWindowDrawList()->AddLine(center + ImVec2(+cExt, -cExt), center + ImVec2(-cExt, +cExt), text_col, 2.0f);

	return pressed;
}

bool PlusButton(const char* str_id)
{
	float sz = ImGui::GetFrameHeight();
	ImRect bb;
	bool pressed = IconButtonEx(str_id, ImVec2(sz, sz), ImGuiButtonFlags_None, bb);

	const ImU32 text_col = ImGui::GetColorU32(ImGuiCol_Text);
	float cExt = ImGui::GetFontSize() * 0.5f * 0.9f - 1.0f;
	ImVec2 center = bb.GetCenter();
	ImGui::GetWindowDrawList()->AddLine(center + ImVec2(-cExt, 0), center + ImVec2(+cExt, 0), text_col, 2.0f);
	ImGui::GetWindowDrawList()->AddLine(center + ImVec2(0, -cExt), center + ImVec2(0, +cExt), text_col, 2.0f);

	return pressed;
}

bool MinusButton(const char* str_id)
{
	float sz = ImGui::GetFrameHeight();
	ImRect bb;
	bool pressed = IconButtonEx(str_id, ImVec2(sz, sz), ImGuiButtonFlags_None, bb);

	const ImU32 text_col = ImGui::GetColorU32(ImGuiCol_Text);
	float cExt = ImGui::GetFontSize() * 0.5f * 0.9f - 1.0f;
	ImVec2 center = bb.GetCenter();
	ImGui::GetWindowDrawList()->AddLine(center + ImVec2(-cExt, 0), center + ImVec2(+cExt, 0), text_col, 2.0f);

	return pressed;
}

bool RetryButton(const char* str_id)
{
	float sz = ImGui::GetFrameHeight();
	ImRect bb;
	bool pressed = IconButtonEx(str_id, ImVec2(sz, sz), ImGuiButtonFlags_None, bb);

	const ImU32 text_col = ImGui::GetColorU32(ImGuiCol_Text);
	float cExt = ImGui::GetFontSize() * 0.5f * 0.7071f - 1.0f;
	ImVec2 center = bb.GetCenter();
	ImGui::GetWindowDrawList()->AddBezierQuadratic(center + ImVec2(0, -cExt), center + ImVec2(+cExt, -cExt), center + ImVec2(+cExt, 0), text_col, 2.0f, 5);
	ImGui::GetWindowDrawList()->AddBezierQuadratic(center + ImVec2(+cExt, 0), center + ImVec2(+cExt, +cExt), center + ImVec2(0, +cExt), text_col, 2.0f, 5);
	ImGui::GetWindowDrawList()->AddBezierQuadratic(center + ImVec2(0, +cExt), center + ImVec2(-cExt, +cExt), center + ImVec2(-cExt, 0), text_col, 2.0f, 5);
	ImGui::GetWindowDrawList()->AddTriangleFilled(center + ImVec2(-cExt-4, 0), center + ImVec2(-cExt, -4), center + ImVec2(-cExt+4, 0), text_col);

	return pressed;
}

bool CircleButton(const char* str_id, bool filled)
{
	float sz = ImGui::GetFrameHeight();
	float radius = ImGui::GetFontSize() * 0.5f * 0.7071f;

	ImRect bb;
	bool pressed = IconButtonEx(str_id, ImVec2(sz, sz), ImGuiButtonFlags_None, bb);

	const ImU32 text_col = ImGui::GetColorU32(ImGuiCol_Text);
	if (filled)
		ImGui::GetWindowDrawList()->AddCircleFilled(bb.GetCenter(), radius, text_col, 20);
	else
		ImGui::GetWindowDrawList()->AddCircle(bb.GetCenter(), radius, text_col, 20, 2.0f);

	return pressed;
}

bool CircularButton(const char* str_id, float size, ImVec4 color, ImGuiButtonFlags flags)
{
	ImGuiContext& g = *GImGui;
	ImGuiWindow* window = ImGui::GetCurrentWindow();
	if (window->SkipItems)
		return false;

	const ImGuiID id = window->GetID(str_id);
	ImVec2 sz(size, size);
	ImRect bb(window->DC.CursorPos, window->DC.CursorPos + sz);
	ImGui::ItemSize(sz);
	if (!ImGui::ItemAdd(bb, id))
		return false;

	bool hovered, held;
	bool pressed = ImGui::ButtonBehavior(bb, id, &hovered, &held, flags);
	ImGui::RenderNavCursor(bb, id);

	// Render
	ImU32 col = tintStyle((held && hovered) ? ImGuiCol_ButtonActive : hovered ? ImGuiCol_ButtonHovered : ImGuiCol_Button, color);
	window->DrawList->AddCircleFilled(bb.GetCenter(), size/2, col, 20);

	IMGUI_TEST_ENGINE_ITEM_INFO(id, str_id, g.LastItemData.StatusFlags);
	return pressed;
}

bool BooleanProperty(const char *label, bool *value, const bool *compare)
{
	ImGuiWindow* window = ImGui::GetCurrentWindow();
	if (window->SkipItems)
		return false;
	ImGui::BeginGroup();
	ImGui::PushID(label);
	ImGui::AlignTextToFramePadding(); // Align text vertically in line with controls
	ImGui::TextUnformatted(label);
	SameLineTrailing(ImGui::GetFrameHeight());
	bool modified = compare && *value != *compare;
	if (modified) ImGui::PushStyleColor(ImGuiCol_FrameBg, tintStyle(ImGuiCol_FrameBg, ImVec4(1,0,0,1)));
	bool updated = ImGui::Checkbox("##Check", value);
	if (modified) ImGui::PopStyleColor();
	if (modified && ImGui::BeginPopupContextItem("C"))
	{
		if (ImGui::Selectable("Reset to Default"))
		{
			*value = *compare;
			updated = true;
		}
		ImGui::EndPopup();
	}
	ImGui::PopID();
	ImGui::EndGroup();
	return updated;
}

bool TextProperty(const char *label, std::string *value, const std::string *compare)
{
	ImGuiWindow* window = ImGui::GetCurrentWindow();
	if (window->SkipItems)
		return false;
	ImGui::BeginGroup();
	ImGui::PushID(label);
	ImGui::AlignTextToFramePadding(); // Align text vertically in line with controls
	ImGui::TextUnformatted(label);
	SameLinePos(SizeWidthDiv3().x+ImGui::GetStyle().ItemSpacing.x);
	bool modified = compare && *value != *compare;
	if (modified) ImGui::PushStyleColor(ImGuiCol_FrameBg, tintStyle(ImGuiCol_FrameBg, ImVec4(1,0,0,1)));
	bool updated = ImGui::InputText("##Check", value);
	if (modified) ImGui::PopStyleColor();
	if (modified && ImGui::BeginPopupContextItem("C"))
	{
		if (ImGui::Selectable("Reset to Default"))
		{
			*value = *compare;
			updated = true;
		}
		ImGui::EndPopup();
	}
	ImGui::PopID();
	ImGui::EndGroup();
	return updated;
}

bool CheckboxInput(const char *label, bool *value)
{
	return BooleanProperty(label, value, nullptr);
}

template<typename Scalar>
static constexpr ImGuiDataType getDataType()
{
	if constexpr (std::is_same_v<Scalar, float>)
		return ImGuiDataType_Float;
	else if constexpr (std::is_same_v<Scalar, double>)
		return ImGuiDataType_Double;
	else if constexpr (std::is_same_v<Scalar, int32_t>)
		return ImGuiDataType_S32;
	else if constexpr (std::is_same_v<Scalar, uint32_t>)
		return ImGuiDataType_U32;
	else if constexpr (std::is_same_v<Scalar, int64_t>)
		return ImGuiDataType_S64;
	else if constexpr (std::is_same_v<Scalar, uint64_t>)
		return ImGuiDataType_U64;
	else
	 	static_assert(std::is_same_v<Scalar, void>);
}

template<typename Scalar>
static bool isSame(const Scalar &a, const Scalar &b)
{
	if constexpr (std::numeric_limits<Scalar>::is_integer)
		return a == b;
	else
		return std::abs(a - b) <= std::max(std::abs(a), std::abs(b)) * std::numeric_limits<Scalar>::epsilon() || (std::isnan(a) && std::isnan(b));
}

template<typename Scalar>
bool ScalarInputN(const char *label, const char *unit, Scalar *value, Scalar *value2, const Scalar *compare, Scalar min, Scalar max, Scalar step, Scalar editFactor, const char *fmt)
{
	ImGuiWindow* window = ImGui::GetCurrentWindow();
	if (window->SkipItems)
		return false;
	auto &style = ImGui::GetStyle();
	ImGui::PushID(label);
	ImGui::BeginGroup();
	ImGui::AlignTextToFramePadding();
	ImGui::TextEx(label, ImGui::FindRenderedTextEnd(label));
	float widthDiv3 = (LineWidth() - style.ItemInnerSpacing.x*2)/3;
	SameLinePos(widthDiv3+style.ItemInnerSpacing.x);
	ImGui::SetNextItemWidth(widthDiv3*2+style.ItemInnerSpacing.x);
	Scalar temp[2] = { *value * editFactor, value2? (*value2 * editFactor) : 0 };
	bool modified = compare && (!isSame(*value, *compare) || (value2 && !isSame(*value2, *compare)));
	if (modified) ImGui::PushStyleColor(ImGuiCol_FrameBg, tintStyle(ImGuiCol_FrameBg, ImVec4(1,0,0,1)));
	if (value2)
		ImGui::InputScalarN("##I", getDataType<Scalar>(), temp, 2, NULL, NULL, fmt);
	else if (step != (Scalar)0)
		ImGui::InputScalarN("##I", getDataType<Scalar>(), temp, 1, &step, NULL, fmt);
	else
		ImGui::InputScalarN("##I", getDataType<Scalar>(), temp, 1, NULL, NULL, fmt);
	if (modified) ImGui::PopStyleColor();
	if (unit && *unit != 0)
	{ // Insert unit as an overlay
		float unitSz = ImGui::CalcTextSize(unit).x;
		if (value2 == nullptr && step > 0)
		{ // Only for single values WITH +/- buttons
			float posRight = ImGui::GetFrameHeight()*2 + style.ItemInnerSpacing.x*3;
			SameLineTrailing(posRight + unitSz);
			ImGui::Text("%s", unit);
		}
		else
		{ // Without +/- buttons (single or double values)
			SameLineTrailing(style.ItemInnerSpacing.x + unitSz);
			ImGui::Text("%s", unit);
			if (value2)
			{
				SameLineTrailing(style.ItemInnerSpacing.x*2 + widthDiv3 + unitSz);
				ImGui::Text("%s", unit);
			}
		}
	}
	ImGui::EndGroup();
	bool update = false;
	if (ImGui::IsItemDeactivatedAfterEdit() || ImGui::IsItemEdited())
	{
		Scalar val = std::clamp(temp[0], min, max) / editFactor;
		if (!isSame(val, *value))
		{
			update = true;
			*value = val;
		}
		if (value2)
		{
			val = std::clamp(temp[1], min, max) / editFactor;
			if (!isSame(val, *value2))
			{
				update = true;
				*value2 = val;
			}
		}
	}
	if (modified && ImGui::BeginPopupContextItem("C"))
	{
		if (ImGui::Selectable("Reset to Default"))
		{
			*value = *compare;
			if (value2) *value2 = *compare;
			update = true;
		}
		ImGui::EndPopup();
	}
	ImGui::PopID();
	return update;
}

template bool ScalarInputN(const char *label, const char *unit, int *value, int *value2, const int *compare, int min, int max, int step, int editFactor, const char *fmt);
template bool ScalarInputN(const char *label, const char *unit, float *value, float *value2, const float *compare, float min, float max, float step, float editFactor, const char *fmt);
template bool ScalarInputN(const char *label, const char *unit, double *value, double *value2, const double *compare, double min, double max, double step, double editFactor, const char *fmt);
template bool SliderInputN(const char *label, int *value, int *value2, int min, int max, int editFactor, const char *fmt);
template bool SliderInputN(const char *label, float *value, float *value2, float min, float max, float editFactor, const char *fmt);
template bool SliderInputN(const char *label, double *value, double *value2, double min, double max, double editFactor, const char *fmt);

template<typename Scalar>
bool ScalarFieldsN(const char *label, const char *unit, int N, Scalar *value, const Scalar *compare, Scalar min, Scalar max, Scalar editFactor, const char *fmt)
{
	ImGuiWindow* window = ImGui::GetCurrentWindow();
	if (window->SkipItems)
		return false;
	auto &style = ImGui::GetStyle();
	ImGui::BeginGroup();
	std::vector<Scalar> temp(N);
	for (int i = 0; i < N; i++)
		temp[i] = value[i] * editFactor;
	bool modified = false;
	if (compare)
	{
		for (int i = 0; i < N; i++)
			if (!isSame(value[i], compare[i]))
				modified = true;
	}
	float width = LineWidthRemaining();
	ImGui::SetNextItemWidth(width);
	if (modified) ImGui::PushStyleColor(ImGuiCol_FrameBg, tintStyle(ImGuiCol_FrameBg, ImVec4(1,0,0,1)));
	ImGui::InputScalarN(label, getDataType<Scalar>(), temp.data(), N, NULL, NULL, fmt);
	if (modified) ImGui::PopStyleColor();
	if (unit && *unit != 0)
	{ // Insert unit as an overlay
		float unitSz = ImGui::CalcTextSize(unit).x;
		float fieldSz = (width - ImGui::GetStyle().ItemInnerSpacing.x*(N-1))/N;
		for (int i = 0; i < N; i++)
		{
			SameLineTrailing(style.ItemInnerSpacing.x*(N-i) + fieldSz*(N-i-1) + unitSz);
			ImGui::Text("%s", unit);
		}
	}
	ImGui::EndGroup();
	bool update = false;
	if (ImGui::IsItemDeactivatedAfterEdit() || ImGui::IsItemEdited())
	{
		for (int i = 0; i < N; i++)
		{
			Scalar val = std::clamp(temp[i], min, max) / editFactor;
			if (!isSame(val, value[i]))
			{
				update = true;
				value[i] = val;
			}
		}
	}
	if (modified && ImGui::BeginPopupContextItem("C"))
	{
		if (ImGui::Selectable("Reset to Default"))
		{
			for (int i = 0; i < N; i++)
				value[i] = compare[i];
			update = true;
		}
		ImGui::EndPopup();
	}
	return update;
}

template bool ScalarFieldsN<float> (const char *label, const char *unit, int N, float *value, const float *compare, float min, float max, float editFactor, const char *fmt);

template<typename Scalar>
bool SliderInputN(const char *label, Scalar *value, Scalar *value2, Scalar min, Scalar max, Scalar editFactor, const char *fmt)
{
	ImGuiWindow* window = ImGui::GetCurrentWindow();
	if (window->SkipItems)
		return false;
	auto &style = ImGui::GetStyle();
	ImGui::PushID(label);
	ImGui::BeginGroup();
	ImGui::AlignTextToFramePadding();
	ImGui::TextEx(label, ImGui::FindRenderedTextEnd(label));
	float widthDiv3 = (LineWidth() - style.ItemInnerSpacing.x*2)/3;
	SameLinePos(widthDiv3+style.ItemInnerSpacing.x);
	ImGui::SetNextItemWidth(widthDiv3*2+style.ItemInnerSpacing.x);
	Scalar temp[2] = { *value * editFactor, value2? (*value2 * editFactor) : 0 };
	ImGui::SliderScalarN("##S", getDataType<Scalar>(), temp, value2? 2 : 1, &min, &max, NULL);
	ImGui::EndGroup();
	bool update = false;
	if (ImGui::IsItemDeactivatedAfterEdit() || ImGui::IsItemEdited())
	{
		Scalar val = temp[0] / editFactor;
		if (!isSame(val, *value))
		{
			update = true;
			*value = val;
		}
		if (value2)
		{
			val = std::clamp(temp[1], min, max) / editFactor;
			if (!isSame(val, *value2))
			{
				update = true;
				*value2 = val;
			}
		}
	}
	ImGui::PopID();
	return update;
}

bool BeginIconDropdown(const char *str_id, ImTextureID iconTex, ImVec2 iconSize, ImGuiComboFlags flags)
{
	ImGui::PushID(str_id);
	const ImGuiID popupID = ImGui::GetID("ctx");
	if (ImGui::ImageButton("btn", iconTex, iconSize))
		ImGui::OpenPopup(popupID);
	ImGui::PopID();
	ImRect contextBB(ImGui::GetItemRectMin(), ImGui::GetItemRectMax());
	return ImGui::BeginComboPopup(popupID, contextBB, flags);
}

bool BeginIconDropdown(const char *icon, const char *str_id, ImGuiComboFlags flags)
{
	const ImGuiID popupID = ImGui::GetID(str_id);
	if (IconButton(icon))
		ImGui::OpenPopup(popupID);
	ImRect contextBB(ImGui::GetItemRectMin(), ImGui::GetItemRectMax());
	return ImGui::BeginComboPopup(popupID, contextBB, flags);
}

bool BeginLabelledCombo(const char* label, const char* preview_value, ImGuiComboFlags flags)
{
	bool showLabel = ImGui::FindRenderedTextEnd(label) != label;
	if (showLabel) BeginLabelledGroup(label);
	else ImGui::BeginGroup();
	ImGui::PushID(label);
	bool open = ImGui::BeginCombo("##Combo", preview_value, flags);
	if (!open)
	{
		ImGui::PopID();
		ImGui::EndGroup();
	}
	return open;
}

void EndLabelledCombo()
{
	ImGui::EndCombo();
	ImGui::PopID();
	ImGui::EndGroup();
}

bool ComboProperty(const char *label, int *current_item, const int *compare_item, const char *items_separated_by_zeros)
{
	if (label) BeginLabelledGroup(label);
	else ImGui::BeginGroup();
	bool modified = compare_item && *current_item != *compare_item;
	if (modified) ImGui::PushStyleColor(ImGuiCol_FrameBg, tintStyle(ImGuiCol_FrameBg, ImVec4(1,0,0,1)));
	ImGui::PushID(label);
	bool edited = ImGui::Combo("##Combo", current_item, items_separated_by_zeros);
	ImGui::PopID();
	if (modified) ImGui::PopStyleColor();
	ImGui::EndGroup();
	return edited;
}

bool BeginInteractiveItemTooltip(const char* str_id)
{
	using namespace ImGui;
	ImGuiContext& g = *GImGui;

	// FIXME: move storage elsewhere.
	static ImGuiID InteractiveTooltipOpenID = 0;
	static ImGuiID InteractiveTooltipCloseID = 0;

	const char* WINDOW_NAME = "Tooltip##InteractiveTooltip";

	ImGuiID id = g.LastItemData.ID;
	if (id == 0)
		id = g.CurrentWindow->GetID(str_id);
	bool input_mode_is_nav = g.NavHighlightItemUnderNav && g.NavCursorVisible;

	if (InteractiveTooltipCloseID != 0 && (g.NavJustMovedToId == InteractiveTooltipCloseID || !input_mode_is_nav))
		InteractiveTooltipCloseID = 0;

	if (IsItemHovered(ImGuiHoveredFlags_ForTooltip))
	{
		bool cancel_open_for_nav = (InteractiveTooltipCloseID != 0 && input_mode_is_nav);
		if (!cancel_open_for_nav)
		{
			InteractiveTooltipOpenID = id;
			SetNextWindowFocus();
		}
	}
	if (InteractiveTooltipOpenID != id)
	{
		g.NextWindowData.ClearFlags(); // We behave like Begin() and need to consume those values
		return false;
	}

	bool hovered_item = IsItemHovered(ImGuiHoveredFlags_RectOnly);
	if (ImGuiWindow* window = FindWindowByName(WINDOW_NAME))
	{
		ImVec2 size = CalcWindowNextAutoFitSize(window);
		ImRect r_outer = GetPopupAllowedExtentRect(window);
		ImVec2 pos = FindBestWindowPosForPopupEx(g.LastItemData.Rect.GetBL(), size, &window->AutoPosLastDirection, r_outer, g.LastItemData.Rect, ImGuiPopupPositionPolicy_ComboBox);
		SetNextWindowPos(pos);
	}

	ImGuiWindowFlags flags =
		ImGuiWindowFlags_Tooltip |
		//ImGuiWindowFlags_NoNav |
		ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_AlwaysAutoResize; // | ImGuiWindowFlags_NoDocking;
	if (!Begin(WINDOW_NAME, NULL, flags))
	{
		End(); // NB: Begin can return false when the popup is completely clipped (e.g. zero size display)
		return false;
	}

	// Hack so nested tooltips will work, for e.g. TextLinkOpenURL(). (#8982)
	g.TooltipPreviousWindow = NULL;

	// Close
	if (!hovered_item)
	{
		if (!input_mode_is_nav && !IsWindowHovered(ImGuiHoveredFlags_ChildWindows | ImGuiHoveredFlags_AllowWhenBlockedByActiveItem))
			InteractiveTooltipOpenID = 0;
		else if (input_mode_is_nav && !IsWindowFocused(ImGuiFocusedFlags_ChildWindows))
			InteractiveTooltipOpenID = 0;
	}
	if (Shortcut(ImGuiKey_Escape))
	{
		InteractiveTooltipOpenID = 0;
		InteractiveTooltipCloseID = id;
	}

	return true;
}

void EndInteractiveItemTooltip()
{
	using namespace ImGui;
	End();
}

bool BeginPopup(const ImGuiID id, ImGuiWindowFlags flags)
{ // Default BeginPopup only takes str_id, but that makes nested calling harder, so this is just a copy using ImGuiID
	ImGuiContext& g = *GImGui;
	if (g.OpenPopupStack.Size <= g.BeginPopupStack.Size) // Early out for performance
	{
		g.NextWindowData.ClearFlags(); // We behave like Begin() and need to consume those values
		return false;
	}
	flags |= ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoSavedSettings;
	return ImGui::BeginPopupEx(id, flags);
}