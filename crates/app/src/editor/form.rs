//! a generic json form: numbers, strings, booleans, lists and objects as
//! egui widgets over a json value. the rules form edits the course's
//! scoring rules with it (the typed rules check each edit), the inspector
//! edits list parameters (spiral rings) with it

use super::json::{self, Value};
use bevy_egui::egui;

/// the value a new list item starts as: a copy of the last one, so a new
/// track segment or ring looks like its neighbour
pub fn new_item(list: &[Value]) -> Value {
    list.last().cloned().unwrap_or(Value::Null)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FieldKind {
    Number,
    Text,
    Bool,
    List,
    Object,
}

impl FieldKind {
    pub const ALL: [FieldKind; 5] = [
        FieldKind::Number,
        FieldKind::Text,
        FieldKind::Bool,
        FieldKind::List,
        FieldKind::Object,
    ];

    pub fn label(self) -> &'static str {
        match self {
            FieldKind::Number => "number",
            FieldKind::Text => "text",
            FieldKind::Bool => "true/false",
            FieldKind::List => "list",
            FieldKind::Object => "object",
        }
    }

    pub fn empty(self) -> Value {
        match self {
            FieldKind::Number => json::num(0.0),
            FieldKind::Text => json::string(""),
            FieldKind::Bool => json::boolean(false),
            FieldKind::List => Value::Array(Vec::new()),
            FieldKind::Object => Value::Object(Default::default()),
        }
    }
}

/// add a field to an object value
pub fn add_field(obj: &mut Value, name: &str, kind: FieldKind) -> Result<(), String> {
    let name = name.trim();
    if name.is_empty() {
        return Err("the field needs a name".into());
    }
    let Value::Object(map) = obj else {
        return Err("only objects have fields".into());
    };
    if map.contains_key(name) {
        return Err(format!("there is already a field {name:?}"));
    }
    map.insert(name.to_string(), kind.empty());
    Ok(())
}

/// the choices of a field by its name (a combo box instead of free text)
pub type Choices<'a> = &'a dyn Fn(&str) -> Option<&'static [&'static str]>;

pub fn no_choices(_: &str) -> Option<&'static [&'static str]> {
    None
}

/// the choice fields of a list param's objects (track segment pieces,
/// colours and sides), from the library's list shapes
pub fn list_choices(
    type_name: &str,
    param: &str,
) -> impl Fn(&str) -> Option<&'static [&'static str]> {
    let fields = courses::library::list_fields(type_name, param);
    move |key: &str| {
        fields?
            .iter()
            .find(|f| f.0 == key && !f.2.is_empty())
            .map(|f| f.2)
    }
}

/// draw a value; true when it changed. `key` is the field name it sits
/// under (for its choices), `id` keeps widget state apart
pub fn edit(ui: &mut egui::Ui, id: egui::Id, key: &str, v: &mut Value, choices: Choices) -> bool {
    match v {
        Value::Null => {
            ui.weak("null");
            false
        }
        Value::Bool(b) => ui.checkbox(b, "").changed(),
        Value::Number(_) => {
            let whole = v.is_i64() || v.is_u64();
            let mut x = v.as_f64().unwrap_or(0.0);
            let mut dv = egui::DragValue::new(&mut x).speed(if whole { 1.0 } else { 0.1 });
            if whole {
                dv = dv.fixed_decimals(0);
            } else {
                dv = dv.max_decimals(6);
            }
            let changed = ui.add(dv).changed();
            if changed {
                *v = json::num(x);
            }
            changed
        }
        Value::String(s) => match choices(key) {
            Some(options) if options.contains(&s.as_str()) => {
                let mut changed = false;
                egui::ComboBox::from_id_salt(id)
                    .selected_text(s.as_str())
                    .show_ui(ui, |ui| {
                        for o in options {
                            if ui.selectable_label(s == o, *o).clicked() && s != o {
                                *s = (*o).to_string();
                                changed = true;
                            }
                        }
                    });
                changed
            }
            _ => ui
                .add(egui::TextEdit::singleline(s).desired_width(160.0))
                .changed(),
        },
        Value::Array(items) => edit_list(ui, id, key, items, choices),
        Value::Object(_) => edit_object(ui, id, v, choices),
    }
}

fn is_leaf(v: &Value) -> bool {
    !matches!(v, Value::Array(_) | Value::Object(_))
}

fn edit_list(
    ui: &mut egui::Ui,
    id: egui::Id,
    key: &str,
    items: &mut Vec<Value>,
    choices: Choices,
) -> bool {
    let mut changed = false;
    let mut remove = None;
    let leaf = items.iter().all(is_leaf);
    ui.vertical(|ui| {
        for (i, item) in items.iter_mut().enumerate() {
            let iid = id.with(i);
            if leaf {
                ui.horizontal(|ui| {
                    ui.weak(format!("{}", i + 1));
                    changed |= edit(ui, iid, key, item, choices);
                    if ui
                        .small_button("x")
                        .on_hover_text("remove this item")
                        .clicked()
                    {
                        remove = Some(i);
                    }
                });
            } else {
                let title = summary(item).unwrap_or_else(|| json::brief(item));
                egui::CollapsingHeader::new(format!("{} {title}", i + 1))
                    .id_salt(iid)
                    .show(ui, |ui| {
                        changed |= edit(ui, iid, key, item, choices);
                        if ui.small_button("remove").clicked() {
                            remove = Some(i);
                        }
                    });
            }
        }
        if ui
            .small_button("+ item")
            .on_hover_text("a copy of the last item")
            .clicked()
        {
            let n = new_item(items);
            items.push(n);
            changed = true;
        }
    });
    if let Some(i) = remove {
        items.remove(i);
        changed = true;
    }
    changed
}

/// a short label for an object in a list: its id, name or piece
fn summary(v: &Value) -> Option<String> {
    let o = v.as_object()?;
    let pick = |k: &str| o.get(k).and_then(Value::as_str).map(str::to_string);
    let main = pick("id")
        .or_else(|| pick("task"))
        .or_else(|| pick("name"))
        .or_else(|| pick("piece"))?;
    Some(match (pick("color"), pick("side")) {
        (Some(c), Some(s)) => format!("{main} {c} {s}"),
        (Some(c), None) => format!("{main} {c}"),
        _ => main,
    })
}

fn edit_object(ui: &mut egui::Ui, id: egui::Id, v: &mut Value, choices: Choices) -> bool {
    let mut changed = false;
    let Value::Object(map) = v else {
        return false;
    };
    let mut remove = None;
    egui::Grid::new(id.with("grid"))
        .num_columns(2)
        .striped(true)
        .show(ui, |ui| {
            for (k, item) in map.iter_mut() {
                if is_leaf(item) {
                    ui.label(k.as_str());
                    ui.horizontal(|ui| {
                        changed |= edit(ui, id.with(k), k, item, choices);
                        if ui
                            .small_button("x")
                            .on_hover_text("remove this field")
                            .clicked()
                        {
                            remove = Some(k.clone());
                        }
                    });
                    ui.end_row();
                }
            }
        });
    for (k, item) in map.iter_mut() {
        if !is_leaf(item) {
            egui::CollapsingHeader::new(format!("{k}  {}", json::brief(item)))
                .id_salt(id.with(k))
                .show(ui, |ui| {
                    changed |= edit(ui, id.with(k), k, item, choices);
                });
        }
    }
    if let Some(k) = remove {
        map.remove(&k);
        changed = true;
    }
    // adding a field: name and kind kept in egui's memory between frames
    let state_id = id.with("new-field");
    let (mut name, mut kind_i) = ui
        .data_mut(|d| d.get_temp::<(String, usize)>(state_id))
        .unwrap_or_default();
    let mut add = false;
    ui.horizontal(|ui| {
        ui.add(
            egui::TextEdit::singleline(&mut name)
                .hint_text("new field")
                .desired_width(100.0),
        );
        egui::ComboBox::from_id_salt(state_id.with("kind"))
            .selected_text(FieldKind::ALL[kind_i.min(4)].label())
            .show_ui(ui, |ui| {
                for (i, k) in FieldKind::ALL.iter().enumerate() {
                    ui.selectable_value(&mut kind_i, i, k.label());
                }
            });
        add = ui.small_button("+ field").clicked();
    });
    if add && add_field(v, &name, FieldKind::ALL[kind_i.min(4)]).is_ok() {
        name.clear();
        changed = true;
    }
    ui.data_mut(|d| d.insert_temp(state_id, (name, kind_i)));
    changed
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn new_items_copy_the_last_one() {
        let list: Vec<Value> =
            json::from_str(r#"[{"piece":"straight"},{"piece":"turn45","side":"left"}]"#).unwrap();
        assert_eq!(new_item(&list), list[1]);
        assert_eq!(new_item(&[]), Value::Null);
    }

    #[test]
    fn fields_are_added_once_with_a_name() {
        let mut o: Value = json::from_str(r#"{"a":1}"#).unwrap();
        add_field(&mut o, "b", FieldKind::List).unwrap();
        assert_eq!(o["b"], Value::Array(vec![]));
        assert!(add_field(&mut o, "a", FieldKind::Number).is_err());
        assert!(add_field(&mut o, " ", FieldKind::Number).is_err());
        let mut n = json::num(1.0);
        assert!(add_field(&mut n, "x", FieldKind::Bool).is_err());
        assert_eq!(
            FieldKind::Object.empty(),
            json::from_str::<Value>("{}").unwrap()
        );
        let seg = list_choices("track", "segments");
        assert!(seg("piece").unwrap().contains(&"turn45"));
        assert_eq!(seg("side"), Some(&["left", "right"][..]));
        assert_eq!(list_choices("spiral", "rings")("outer_diameter"), None);
        assert_eq!(no_choices("piece"), None);
        let seg: Value =
            json::from_str(r#"{"piece":"turn45","color":"blue","side":"left"}"#).unwrap();
        assert_eq!(summary(&seg).as_deref(), Some("turn45 blue left"));
    }
}
