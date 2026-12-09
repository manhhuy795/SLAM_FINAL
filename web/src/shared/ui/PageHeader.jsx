// One header shape for every page: title, one line saying what the page is for, actions on the right.
export default function PageHeader({ title, description, actions = null }) {
  return (
    <div className="page-heading">
      <div>
        <h1>{title}</h1>
        {description && <p>{description}</p>}
      </div>
      {actions && <div className="page-heading-actions">{actions}</div>}
    </div>
  );
}
